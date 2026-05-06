clear; clc;

%% 1. LOAD MPC CONTROLLER
% Ensure the .mat file contains a fully configured mpcobj
load bluerov_controller.mat 

mpcverbosity('off');
warning('off', 'all')

% Configure Noise Model ONCE here
% mpcobj.Model.Noise = ss(zeros(12), eye(12), eye(12), zeros(12), mpcobj.Ts);
warning('off','all')

mpcstateobj = mpcstate(mpcobj);

%% 2. CREATE ROS 2 NODE
node = ros2node("/bluerov2_mpc_control");

%% 3. CREATE PUBLISHERS
num_thrusters = 8;
thrusterPub = cell(num_thrusters,1);
for i = 1:num_thrusters
    topic = sprintf("/model/bluerov2_heavy/joint/thruster%d_joint/cmd_thrust", i);
    thrusterPub{i} = ros2publisher(node, topic, "std_msgs/Float64");
end

%% 4. SUBSCRIBE TO ODOMETRY
odomSub = ros2subscriber(node, ...
    "/model/bluerov2_heavy/odometry", ...
    "nav_msgs/Odometry", ...
    @(msg) odomCallback(msg, mpcobj, mpcstateobj, thrusterPub));

disp("BlueROV2-Heavy MPC Active...");
cleanupObj = onCleanup(@() stopThrusters(thrusterPub));

disp("============================================");
disp("   MPC IS RUNNING. Press ENTER to stop.     ");
disp("============================================");

% Print the Column Headers once
fprintf('%-8s %-8s %-8s %-8s % -8s | %-7s %-7s %-7s %-7s %-7s %-7s %-7s %-7s\n', ...
    'ErrX', 'ErrY', 'ErrZ', 'ErrYaw', 'ErrPitch', 'T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'T7', 'T8');

input('');

clear node odomSub cleanupObj

%% 5. CLEAN CALLBACK FUNCTION
function odomCallback(msg, mpcobj, mpcstateobj, thrusterPub)
    try
        % --- 1. Extract State ---
        pos = msg.pose.pose.position;
        ori = msg.pose.pose.orientation;
        v   = msg.twist.twist.linear;
        w   = msg.twist.twist.angular;
        
        % MATLAB returns [yaw pitch roll]
        eul = quat2eul([ori.w ori.x ori.y ori.z]);
        yaw_enu = eul(1);
        pitch_enu = eul(2);
        roll_enu = eul(3);

        % Translate ENU to NED - Gazebo to MPC
        x_ned = pos.x;
        y_ned = -pos.y;
        z_ned = -pos.z;

        roll_ned = roll_enu;
        pitch_ned = -pitch_enu;
        yaw_ned = -yaw_enu;

        vx_ned = v.x;
        vy_ned = -v.y;
        vz_ned = -v.z;
        
        wx_ned = w.x;
        wy_ned = -w.y;
        wz_ned = -w.z;
        
        % Current state vector [12x1]
        xk = [x_ned; y_ned; z_ned; roll_ned; pitch_ned; yaw_ned; vx_ned; vy_ned; vz_ned; wx_ned; wy_ned; wz_ned];

        % --- 2. Reference (Dive Target) ---
        persistent x_target y_target z_target yaw_target pitch_target
        if isempty(x_target)
            x_target = x_ned; y_target = y_ned; z_target = z_ned; yaw_target = yaw_ned; pitch_target = pitch_ned;

            mpcstateobj.Plant = xk;
        end

        % ---Zero speed station keep---
        % TARGET: remain at z = 5 (level vehicle is spawned in in sim
        % startup line)
        % z_target = 5.0;
        
        % ---Zero speed depth change---
        % TARGET: Dive 1 meter deep
        % z_target = 1.0; 

        % ---At Speed Depth Keeping---
        % TARGET: Move 5m along y-axis
        % y_target = 5;

        % ---At speed depth change---
        % TARGET: Move 5m forward and rise to z = 1
        % x_target = 5.0;
        % z_target = 1.0;

        % ---Heading change---
        % TARGET: Rotate 90 degrees
        % yaw_target = pi;


        % --- Zero Speed Pitch Hold ---
        % TARGET: Hold x, y, z, and yaw - tilt 20 degrees nose-up
        % pitch_target = 20*(pi/180);

        % --- 3. Compute MPC ---
        %yref = [x_target; y_target; z_target; 0; 0; yaw_target; zeros(6,1)];
        %u_thr = mpcmove(mpcobj, mpcstateobj, xk, yref);

        %fprintf('Thruster Commands : [%6.2f, %6.2f, %6.2f, %6.2f, %6.2f, %6.2f, %6.2f, %6.2f]\n', ...
        %u_thr(1), u_thr(2), u_thr(3), u_thr(4), u_thr(5), u_thr(6), u_thr(7), u_thr(8));


        % report all positional errors
        error_x = x_target - x_ned;
        error_y = y_target - y_ned;
        error_z = z_target - z_ned;
        error_yaw = (yaw_target - yaw_ned) * (180/pi);

        % =================================================================

        % 1. Calculate the raw errors in the World Frame
        err_x_world = x_target - x_ned;
        err_y_world = y_target - y_ned;
        err_yaw     = yaw_target - yaw_ned;
        error_pitch = (pitch_target - pitch_ned) * (180/pi);

        
        % 2. Normalize Yaw Error to safely wrap between -pi and pi 
        % (This permanently fixes the 180-degree spinout bug!)
        err_yaw = atan2(sin(err_yaw), cos(err_yaw));

        % 3. Rotate World X/Y Errors into the Vehicle's Body Frame
        err_x_body =  cos(yaw_ned)*err_x_world + sin(yaw_ned)*err_y_world;
        err_y_body = -sin(yaw_ned)*err_x_world + cos(yaw_ned)*err_y_world;

        % 4. TRICK THE MPC: Tell it that it is always currently at [X=0, Y=0, Yaw=0]
        xk_body = [0; 0; z_ned; roll_ned; pitch_ned; 0; vx_ned; vy_ned; vz_ned; wx_ned; wy_ned; wz_ned];
        
        % 5. Set the target as the relative body distances
        yref_body = [err_x_body; err_y_body; z_target; 0; pitch_target; err_yaw; zeros(6,1)];

        % 6. Calculate Thruster Commands
        u_thr = mpcmove(mpcobj, mpcstateobj, xk_body, yref_body);


        fprintf('%-8.2f %-8.2f %-8.2f %-8.2f %-8.2f | %-7.2f %-7.2f %-7.2f %-7.2f %-7.2f %-7.2f %-7.2f %-7.2f\n', ...
            error_x, error_y, error_z, error_yaw, error_pitch, ...
            u_thr(1), u_thr(2), u_thr(3), u_thr(4), u_thr(5), u_thr(6), u_thr(7), u_thr(8));

        % =================================================================


        % --- 4. Publish to Gazebo ---
        u_thr = max(min(u_thr, 45), -40); % T200 saturation limits
        
        % report error
        % error_z = z_target - z_ned;
        % fprintf('Current Z: %.2f | Target Z: %.2f | Error: %.2f\n', z_ned, z_target, error_z);
        
        for i = 1:8
            msg_out = ros2message("std_msgs/Float64");
            msg_out.data = u_thr(i);
            send(thrusterPub{i}, msg_out);
        end

    catch ME
        fprintf("Error in Callback: %s\n", ME.message);
        stopThrusters(thrusterPub);
    end
end

%% 6. STOP THRUSTERS FUNCTION
function stopThrusters(thrusterPub)
    for i = 1:length(thrusterPub)
        msg = ros2message("std_msgs/Float64");
        msg.data = 0.0;
        send(thrusterPub{i}, msg);
    end
    disp("Thrusters safely shut down.");
end