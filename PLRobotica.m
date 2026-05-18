%% TRABAJO FINAL - PARTE 1: EXPLORACIÓN Y MAPEO CON AMIGOBOT (MATLAB/ROS)

clear; close all; clc; rosshutdown; 
%% INICIALIZACIÓN DE ROS (COMPLETAR ESPACIOS CON LAS DIRECCIONES IP)
setenv('ROS_MASTER_URI','');
setenv('ROS_IP','');
rosinit() % Inicialización de ROS en la IP correspondiente

% Suscriptores
odom_sub = rossubscriber('/robot0/odom', 'BufferSize', 5);
laser_sub = rossubscriber('/robot0/laser_0', 'BufferSize', 5);
% Publicador de velocidades
cmd_pub = rospublisher('/robot0/cmd_vel', 'geometry_msgs/Twist');
cmd_msg = rosmessage(cmd_pub);

%% PARÁMETROS DEL MAPA
res = 0.06;            % 6 cm por celda
world_width = 15;      % metros
world_height = 15;
map_size_x = round(world_width / res);   % 250
map_size_y = round(world_height / res);  % 250

% Inicializar mapa: 0.5 = desconocido, 1 = libre, 0 = ocupado
mapa = 0.5 * ones(map_size_y, map_size_x);

% Límites para conversión de coordenadas
min_x = 0; max_x = world_width;
min_y = 0; max_y = world_height;

%% PARÁMETROS DE NAVEGACIÓN
% Velocidades máximas
max_lin_vel = 1.0;   % m/s
max_ang_vel = 1.0;   % rad/s

% Umbrales para evasión de obstáculos
dist_seguridad = 0.4;   % metros (distancia mínima al obstáculo)
dist_freno = 0.6;       % a partir de aquí empieza a frenar

% Control angular (PID simple hacia objetivo)
Kp_ang = 1.2;
Kd_ang = 0.1;
error_ang_prev = 0;

% Tiempo de exploración
tiempo_max = 300;      % 5 minutos
t_start = tic;

%% VARIABLES DE ESTADO
pose_robot = [0; 0; 0];  % [x; y; theta] en coordenadas globales
target = [];             % objetivo actual (frontera) en [x; y] mundiales
target_updated = false;

% Intervalo de recálculo de fronteras (cada 2 seg)
t_frontier = tic;
frontier_interval = 2.0;

% Visualización
figure('Name', 'Mapa de ocupación en construcción');
h_img = imshow(flipud(mapa), 'InitialMagnification', 'fit');
colormap(gray);
title('Mapa de ocupación (negro=ocupado, blanco=libre, gris=desconocido)');
drawnow;

%% BUCLE PRINCIPAL
fprintf('Iniciando exploración por fronteras. Tiempo máximo: %d segundos.\n', tiempo_max);

while toc(t_start) < tiempo_max
    % 1. Obtener odometría y láser
    odom_msg = receive(odom_sub, 1);
    if isempty(odom_msg)
        continue;
    end
    % Actualizar pose del robot (coordenadas globales)
    pose_robot(1) = odom_msg.Pose.Pose.Position.X;
    pose_robot(2) = odom_msg.Pose.Pose.Position.Y;
    % Extraer orientación (cuaternión a ángulo yaw)
    q = odom_msg.Pose.Pose.Orientation;
    yaw = atan2(2*(q.W*q.Z + q.X*q.Y), 1 - 2*(q.Y^2 + q.Z^2));
    pose_robot(3) = yaw;
    
    % Recibir láser (pueden llegar mensajes antiguos, tomar el último)
    laser_msg = receive(laser_sub, 0.5);
    if isempty(laser_msg)
        continue;
    end
    
    % 2. Actualizar mapa de ocupación mediante ray tracing
    actualizarMapaConLaser(laser_msg, pose_robot, mapa, res, min_x, max_y);
    
    % 3. Cada cierto tiempo, recalcular fronteras y elegir objetivo
    if toc(t_frontier) >= frontier_interval || isempty(target)
        frontiers = findFrontiers(mapa, res, pose_robot(1:2), min_x, min_y);
        if ~isempty(frontiers)
            % Seleccionar la frontera más cercana (índice 1 porque ya vienen ordenadas)
            target = frontiers(1, :);   % [x, y] global
            target_updated = true;
            fprintf('Nueva frontera seleccionada: (%.2f, %.2f)\n', target(1), target(2));
        else
            target = [];
            target_updated = false;
            % Si no hay fronteras, detenerse (exploración completa)
            cmd_msg.Linear.X = 0;
            cmd_msg.Angular.Z = 0;
            send(cmd_pub, cmd_msg);
            fprintf('Mapa explorado por completo. Deteniendo robot.\n');
            break;
        end
        t_frontier = tic;
    end
    
    % 4. Control de navegación hacia objetivo con evasión reactiva
    if ~isempty(target)
        [lin_vel, ang_vel, error_ang_prev] = reactiveControl(pose_robot, target, ...
            laser_msg, dist_seguridad, dist_freno, max_lin_vel, max_ang_vel, ...
            Kp_ang, Kd_ang, error_ang_prev);
    else
        lin_vel = 0;
        ang_vel = 0;
    end
    
    % Publicar velocidades
    cmd_msg.Linear.X = lin_vel;
    cmd_msg.Angular.Z = ang_vel;
    send(cmd_pub, cmd_msg);
    
    % 5. Visualización periódica (cada 0.5 seg)
    if mod(toc(t_start), 0.5) < 0.05
        % Mostrar mapa (flipud para que origen coincida con esquina superior izquierda)
        set(h_img, 'CData', flipud(mapa));
        title(sprintf('Mapa - Tiempo restante: %.1f s', tiempo_max - toc(t_start)));
        drawnow;
    end
    
    % Pequeña pausa para evitar saturar
    pause(0.02);
end

%% FIN DE EXPLORACIÓN: Guardar mapa y detener robot
fprintf('Tiempo finalizado. Guardando mapa...\n');
cmd_msg.Linear.X = 0;
cmd_msg.Angular.Z = 0;
send(cmd_pub, cmd_msg);

% Guardar array mapa como imagen PNG
% Escalar de [0,1] (0.5 es desconocido) a uint8 [0,255]
img = uint8(255 * mapa);
imwrite(img, 'mapa_explorado.png');
fprintf('Mapa guardado como "mapa_explorado.png"\n');

% Desconectar ROS
rosshutdown;
disp('Exploración completada.');

%% ==================== FUNCIONES AUXILIARES ====================

function actualizarMapaConLaser(laser_msg, pose, mapa, res, min_x, max_y)
    % Actualiza el mapa de ocupación usando ray tracing del láser.
    % Entradas:
    %   laser_msg - mensaje LaserScan
    %   pose - [x, y, theta] del robot en coordenadas globales
    %   mapa - matriz de ocupación (se modifica directamente)
    %   res - resolución en m/celda
    %   min_x, max_y - límites del mundo (para conversión)
    
    % Parámetros del láser
    ranges = laser_msg.Ranges;
    angle_min = laser_msg.AngleMin;
    angle_inc = laser_msg.AngleIncrement;
    max_range = laser_msg.RangeMax;
    
    % Posición del robot en el mundo
    x_r = pose(1);
    y_r = pose(2);
    theta_r = pose(3);
    
    % Recorrer cada haz
    for i = 1:length(ranges)
        d = ranges(i);
        if d < laser_msg.RangeMin || d > max_range
            continue;   % lectura inválida
        end
        % Ángulo del haz en el sistema del robot
        ang_rel = angle_min + (i-1)*angle_inc;
        % Ángulo absoluto en el mundo
        ang_abs = theta_r + ang_rel;
        
        % Coordenadas del punto de impacto (obstáculo)
        x_occ = x_r + d * cos(ang_abs);
        y_occ = y_r + d * sin(ang_abs);
        
        % Convertir a índices del mapa (fila, columna)
        [row_occ, col_occ] = worldToMap(x_occ, y_occ, res, min_x, max_y);
        if row_occ >= 1 && row_occ <= size(mapa,1) && col_occ >= 1 && col_occ <= size(mapa,2)
            % Celda ocupada
            mapa(row_occ, col_occ) = 0;
        end
        
        % Marcar celdas libres a lo largo del rayo (trazado de Bresenham)
        % Punto origen (robot)
        [row_r, col_r] = worldToMap(x_r, y_r, res, min_x, max_y);
        % Lista de celdas entre origen y obstáculo (sin incluir la ocupada)
        [free_rows, free_cols] = bresenhamLine(row_r, col_r, row_occ, col_occ);
        for j = 1:length(free_rows)
            r = free_rows(j);
            c = free_cols(j);
            % Excluir la celda del obstáculo si se incluyó accidentalmente
            if r == row_occ && c == col_occ
                continue;
            end
            if r >= 1 && r <= size(mapa,1) && c >= 1 && c <= size(mapa,2)
                if mapa(r,c) ~= 0   % no sobreescribir ocupado si ya lo está
                    mapa(r,c) = 1;  % libre
                end
            end
        end
    end
end

function [row, col] = worldToMap(x, y, res, min_x, max_y)
    % Convierte coordenadas globales (x,y) a índices del mapa.
    % Considera que el mapa tiene origen superior izquierdo (fila 1 = y = max_y)
    % y columna 1 = x = min_x.
    col = floor((x - min_x) / res) + 1;
    row = floor((max_y - y) / res) + 1;
    % Asegurar límites
    row = max(1, min(row, round((max_y - min_y)/res)));
    col = max(1, min(col, round((max_x - min_x)/res)));
end

function [x, y] = mapToWorld(row, col, res, min_x, max_y)
    % Convierte índices del mapa a coordenadas globales (centro de la celda).
    x = (col - 0.5) * res + min_x;
    y = max_y - (row - 0.5) * res;
end

function [x_coords, y_coords] = bresenhamLine(r0, c0, r1, c1)
    % Algoritmo de Bresenham para obtener todos los puntos (enteros)
    % entre (r0,c0) y (r1,c1). Devuelve vectores de filas y columnas.
    dr = abs(r1 - r0);
    dc = abs(c1 - c0);
    sr = sign(r1 - r0);
    sc = sign(c1 - c0);
    err = dr - dc;
    r = r0; c = c0;
    x_coords = r; y_coords = c;
    while ~(r == r1 && c == c1)
        e2 = 2*err;
        if e2 > -dc
            err = err - dc;
            r = r + sr;
        end
        if e2 < dr
            err = err + dr;
            c = c + sc;
        end
        x_coords = [x_coords; r];
        y_coords = [y_coords; c];
    end
end

function frontiers = findFrontiers(mapa, res, robot_xy, min_x, min_y)
    % Detecta fronteras (celdas libres adyacentes a desconocidas).
    % Devuelve matriz Nx2 con coordenadas globales (x,y) de los centroides
    % de clusters de frontera, ordenados por distancia al robot.
    [rows, cols] = size(mapa);
    frontier_mask = false(rows, cols);
    
    % 4-vecindad
    for i = 2:rows-1
        for j = 2:cols-1
            if mapa(i,j) == 1   % celda libre
                % Verificar si algún vecino es desconocido (0.5)
                neighbors = [mapa(i-1,j), mapa(i+1,j), mapa(i,j-1), mapa(i,j+1)];
                if any(neighbors == 0.5)
                    frontier_mask(i,j) = true;
                end
            end
        end
    end
    
    % Encontrar componentes conectados (bwconncomp)
    cc = bwconncomp(frontier_mask, 4);
    if cc.NumObjects == 0
        frontiers = [];
        return;
    end
    
    % Para cada componente, calcular centroide en coordenadas globales
    centroids = zeros(cc.NumObjects, 2);
    for k = 1:cc.NumObjects
        idx = cc.PixelIdxList{k};
        [rows_k, cols_k] = ind2sub([rows, cols], idx);
        % Centroide promedio (índices)
        mean_row = mean(rows_k);
        mean_col = mean(cols_k);
        % Convertir a coordenadas globales
        [x, y] = mapToWorld(mean_row, mean_col, res, min_x, max_y);
        centroids(k, :) = [x, y];
    end
    
    % Ordenar por distancia euclídea al robot
    distancias = sqrt((centroids(:,1)-robot_xy(1)).^2 + (centroids(:,2)-robot_xy(2)).^2);
    [~, idx_sort] = sort(distancias);
    frontiers = centroids(idx_sort, :);
end

function [lin_vel, ang_vel, err_prev] = reactiveControl(pose, target, laser_msg, ...
    d_safe, d_brake, max_lin, max_ang, Kp, Kd, err_prev)
    % Control reactivo: combina dirección al objetivo con evasión de obstáculos
    % basada en el láser. Devuelve velocidades lineal y angular.
    % pose = [x, y, theta]
    % target = [x_t, y_t]
    
    % 1. Calcular error angular hacia el objetivo
    dx = target(1) - pose(1);
    dy = target(2) - pose(2);
    ang_deseado = atan2(dy, dx);
    error_ang = ang_deseado - pose(3);
    % Normalizar a [-pi, pi]
    error_ang = atan2(sin(error_ang), cos(error_ang));
    
    % 2. Obtener distancia mínima del láser en el sector frontal
    ranges = laser_msg.Ranges;
    angle_min = laser_msg.AngleMin;
    angle_inc = laser_msg.AngleIncrement;
    indices_frontales = find(abs(angle_min + (0:length(ranges)-1)*angle_inc) < pi/3); % +/-60°
    if isempty(indices_frontales)
        dist_min = inf;
    else
        dist_min = min(ranges(indices_frontales));
    end
    
    % 3. Modificar velocidad lineal según distancia al obstáculo
    if dist_min < d_safe
        lin_vel = 0;
    elseif dist_min < d_brake
        lin_vel = max_lin * ((dist_min - d_safe) / (d_brake - d_safe));
    else
        lin_vel = max_lin;
    end
    
    % 4. Modificar velocidad angular: si hay obstáculo muy cerca, girar para evitarlo
    if dist_min < d_safe
        % Buscar la dirección con mayor espacio (gap)
        ang_evasion = findLargestGap(ranges, angle_min, angle_inc);
        ang_vel = ang_evasion;   % velocidad angular pura
    else
        % Control PID hacia objetivo
        P = Kp * error_ang;
        D = Kd * (error_ang - err_prev);
        ang_vel = P + D;
        % Limitar
        ang_vel = max(-max_ang, min(max_ang, ang_vel));
        err_prev = error_ang;
    end
end

function ang_evasion = findLargestGap(ranges, angle_min, angle_inc)
    % Encuentra la dirección (ángulo) del gap más ancho en las lecturas del láser.
    % Devuelve velocidad angular (rad/s) normalizada a [-1,1] aproximadamente.
    n = length(ranges);
    angles = angle_min + (0:n-1)*angle_inc;
    % Considerar solo rangos válidos y dentro de un rango máximo (2m)
    valid = (ranges > 0.1) & (ranges < 3.0);
    % Detectar gaps: donde hay lecturas grandes o inválidas
    gap_start = [];
    gap_end = [];
    in_gap = false;
    for i = 1:n
        if ~valid(i) && ~in_gap
            in_gap = true;
            gap_start = i;
        elseif valid(i) && in_gap
            in_gap = false;
            gap_end = i-1;
            % Guardar gap
            % ...
        end
    end
    % Simulación simplificada: girar hacia el lado con menor densidad de obstáculos
    % Calcular "coste" izquierda (-90°) y derecha (+90°)
    idx_left = angles > -pi/2 & angles < 0;
    idx_right = angles > 0 & angles < pi/2;
    dist_left = mean(ranges(idx_left & valid));
    dist_right = mean(ranges(idx_right & valid));
    if isnan(dist_left) && ~isnan(dist_right)
        ang_evasion = -0.8;  % girar izquierda
    elseif isnan(dist_right) && ~isnan(dist_left)
        ang_evasion = 0.8;   % girar derecha
    elseif isnan(dist_left) && isnan(dist_right)
        ang_evasion = 0.5;
    else
        if dist_left > dist_right
            ang_evasion = -0.6;
        else
            ang_evasion = 0.6;
        end
    end
end

%% NOTA: Para la segunda parte (identificación de círculos), añadir una función
% que procese el mapa final (matriz mapa) y detecte contornos circulares
% mediante transformada de Hough o ajuste de círculos por mínimos cuadrados.
% Ejemplo: 
%   [centros, radios] = imfindcircles(imcomplement(im2uint8(mapa>0.5)), [20 100]);