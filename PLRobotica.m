%% TRABAJO FINAL - PARTE 1: EXPLORACIÓN Y MAPEO CON AMIGOBOT (MATLAB/ROS)
clear; close all; clc; rosshutdown; 
setenv('ROS_MASTER_URI','http://192.168.1.33:11311');
setenv('ROS_IP','192.168.1.57');
rosinit;

%% EXPLORACIÓN CON SONARES (y láser opcional para mapa)
clear; close all; clc;
rosshutdown;
rosinit;

% Publicador de velocidades
cmd_pub = rospublisher('/robot0/cmd_vel', 'geometry_msgs/Twist');
cmd_msg = rosmessage(cmd_pub);

% Suscriptores
odom_sub = rossubscriber('/robot0/odom');
% Sonares: 0 (frontal), 2 (derecha), 5 (izquierda), 7 (trasero) - según tu petición
sonar_front = rossubscriber('/robot0/sonar_0');
sonar_right = rossubscriber('/robot0/sonar_2');
sonar_left  = rossubscriber('/robot0/sonar_5');
sonar_back  = rossubscriber('/robot0/sonar_7');
% Láser (opcional, si falla no pasa nada)
try
    laser_sub = rossubscriber('/robot0/laser_1');
    laser_disponible = true;
catch
    laser_disponible = false;
    warning('Láser no disponible. Solo se usan sonares.');
end

pause(2);

%% Parámetros del mapa (aunque no usemos láser, inicializamos)
res = 0.06;
x_min = 0; x_max = 15;
y_min = 0; y_max = 15;
n_rows = round((y_max - y_min)/res);
n_cols = round((x_max - x_min)/res);
mapa = 0.5 * ones(n_rows, n_cols);

%% Parámetros de navegación
vel_lineal = 0.5;        % m/s
vel_angular = 1.0;       % rad/s
dist_seguridad = 0.5;     % metros (si sonar frontal < esto, gira)
tiempo_max = 300;         % 5 minutos
t_inicio = tic;
t_cambio_aleatorio = tic;
intervalo_cambio = 5;     % cambiar dirección cada 5 segundos

%% Función para obtener pose
function pose = getPose(odom_sub)
    msg = receive(odom_sub, 0.5);
    if isempty(msg)
        pose = [NaN; NaN; NaN];
        return;
    end
    x = msg.Pose.Pose.Position.X;
    y = msg.Pose.Pose.Position.Y;
    q = msg.Pose.Pose.Orientation;
    theta = atan2(2*(q.W*q.Z + q.X*q.Y), 1 - 2*(q.Y^2 + q.Z^2));
    pose = [x; y; theta];
end

%% Bucle principal
fprintf('Explorando con sonares (frontales).\n');

while toc(t_inicio) < tiempo_max
    % Leer odometría
    pose = getPose(odom_sub);
    if isnan(pose(1)); continue; end
    x = pose(1); y = pose(2); theta = pose(3);
    
    % Leer sonar frontal
    sonar_f_msg = receive(sonar_front, 0.1);
    dist_frontal = inf;
    if ~isempty(sonar_f_msg)
        dist_frontal = sonar_f_msg.Range_;
    end
    
    % Opcional: actualizar mapa con láser si está disponible
    if laser_disponible
        laser_msg = receive(laser_sub, 0.1);
        if ~isempty(laser_msg)
            % Función simple de actualización de mapa (ray tracing)
            ranges = laser_msg.Ranges;
            angle_min = laser_msg.AngleMin;
            angle_inc = laser_msg.AngleIncrement;
            for i = 1:length(ranges)
                d = ranges(i);
                if d < laser_msg.RangeMin || d > laser_msg.RangeMax; continue; end
                ang = theta + (angle_min + (i-1)*angle_inc);
                x_occ = x + d*cos(ang);
                y_occ = y + d*sin(ang);
                col = floor((x_occ - x_min)/res) + 1;
                row = floor((y_max - y_occ)/res) + 1;
                if row>=1 && row<=n_rows && col>=1 && col<=n_cols
                    mapa(row, col) = 0;
                end
                % Marcar libres (simplificado: solo celdas cercanas)
                for paso = 1:floor(d/res)
                    t = paso*res/d;
                    x_free = x + t*(x_occ - x);
                    y_free = y + t*(y_occ - y);
                    col_f = floor((x_free - x_min)/res) + 1;
                    row_f = floor((y_max - y_free)/res) + 1;
                    if row_f>=1 && row_f<=n_rows && col_f>=1 && col_f<=n_cols
                        if mapa(row_f, col_f) ~= 0
                            mapa(row_f, col_f) = 1;
                        end
                    end
                end
            end
        end
    end
    
    % Lógica de evasión con sonar frontal
    if dist_frontal < dist_seguridad
        % Obstáculo delante: girar a la derecha (ángulo negativo) durante un tiempo fijo
        cmd_msg.Linear.X = 0;
        cmd_msg.Angular.Z = vel_angular;  % girar derecha
        send(cmd_pub, cmd_msg);
        % Esperar un poco para completar el giro (aproximadamente 90 grados)
        pause(1.6);  % tiempo para girar ~90 grados a 1 rad/s (1.57 rad, pero damos 1.6s)
    else
        % Avanzar normalmente
        cmd_msg.Linear.X = vel_lineal;
        % Cambio aleatorio de dirección cada cierto tiempo
        if toc(t_cambio_aleatorio) > intervalo_cambio
            % Ángulo aleatorio entre -60 y +60 grados
            ang_cambio = (rand - 0.5) * pi/3;
            cmd_msg.Angular.Z = ang_cambio;
            t_cambio_aleatorio = tic;
        else
            cmd_msg.Angular.Z = 0;
        end
        send(cmd_pub, cmd_msg);
    end
    
    % Visualización del mapa (cada 0.5 segundos)
    if mod(toc(t_inicio), 0.5) < 0.05
        imshow(flipud(mapa), 'InitialMagnification', 'fit');
        colormap(gray);
        explorado = 100 * sum(mapa(:)~=0.5) / numel(mapa);
        title(sprintf('Explorado: %.1f%%  Tiempo: %.0f s', explorado, toc(t_inicio)));
        drawnow;
    end
    
    pause(0.05);
end

% Parar robot
cmd_msg.Linear.X = 0; cmd_msg.Angular.Z = 0;
send(cmd_pub, cmd_msg);
imwrite(uint8(255*mapa), 'mapa_explorado.png');
fprintf('Mapa guardado.\n');
rosshutdown;