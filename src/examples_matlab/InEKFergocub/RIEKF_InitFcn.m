%% Load Data
addpath("/home/lomoretti/repos/component_bipedal-locomotion/code/python/iekf/dataset/");
load("robot_logger_device_2025_07_18_10_21_29_ergoCubSN001.mat");

w = struct();
w.data = squeeze(robot_logger_device.gyros.waist_imu_0.data);
w.time = squeeze(robot_logger_device.gyros.waist_imu_0.timestamps);

a = struct();
a.data = squeeze(robot_logger_device.accelerometers.waist_imu_0.data);
a.time = squeeze(robot_logger_device.accelerometers.waist_imu_0.timestamps);

idx_joints = [5:11, 15:18, 22:33]; % only some joints considered by kindyn
s = struct();
s.data = squeeze(robot_logger_device.joints_state.positions.data);
s.data = s.data(idx_joints,:);
s.time = squeeze(robot_logger_device.joints_state.positions.timestamps);

s_dot = struct();
s_dot.data = squeeze(robot_logger_device.joints_state.velocities.data);
s_dot.data = s_dot.data(idx_joints,:);
s_dot.time = squeeze(robot_logger_device.joints_state.velocities.timestamps);

root_link_position_odometry = struct();
root_link_position_odometry.data = squeeze(robot_logger_device.walking.root_link.position.measured.data);
root_link_position_odometry.time = squeeze(robot_logger_device.walking.root_link.position.measured.timestamps);

root_link_linear_velocity_odometry = struct();
root_link_linear_velocity_odometry.data = squeeze(robot_logger_device.walking.root_link.linear_velocity.measured.data);
root_link_linear_velocity_odometry.time = squeeze(robot_logger_device.walking.root_link.linear_velocity.measured.timestamps);

root_link_rpy_odometry = struct();
root_link_rpy_odometry.data = squeeze(robot_logger_device.walking.root_link.orientation.measured.data);
root_link_rpy_odometry.time = squeeze(robot_logger_device.walking.root_link.orientation.measured.timestamps);

root_link_angular_velocity_odometry = struct();
root_link_angular_velocity_odometry.data = squeeze(robot_logger_device.walking.root_link.angular_velocity.measured.data);
root_link_angular_velocity_odometry.time = squeeze(robot_logger_device.walking.root_link.angular_velocity.measured.timestamps);

fz_right_front = struct();
tmp = squeeze(robot_logger_device.cartesian_wrenches.right_front_wrench_client.data);
fz_right_front.data = tmp(3,:);
fz_right_front.time = squeeze(robot_logger_device.cartesian_wrenches.right_front_wrench_client.timestamps);

fz_right_rear = struct();
tmp = squeeze(robot_logger_device.cartesian_wrenches.right_rear_wrench_client.data);
fz_right_rear.data = tmp(3,:);
fz_right_rear.time = squeeze(robot_logger_device.cartesian_wrenches.right_rear_wrench_client.timestamps);

fz_left_front = struct();
tmp = squeeze(robot_logger_device.cartesian_wrenches.left_front_wrench_client.data);
fz_left_front.data = tmp(3,:);
fz_left_front.time = squeeze(robot_logger_device.cartesian_wrenches.left_front_wrench_client.timestamps);

fz_left_rear = struct();
tmp = squeeze(robot_logger_device.cartesian_wrenches.left_rear_wrench_client.data);
fz_left_rear.data = tmp(3,:);
fz_left_rear.time = squeeze(robot_logger_device.cartesian_wrenches.left_rear_wrench_client.timestamps);

dt=0.002;
time = root_link_position_odometry.time(1):dt:root_link_position_odometry.time(end);

% interpolate data
new_data = [];
for i = 1:size(w.data, 1)
    new_data(i,:)=interp1(w.time,w.data(i,:),time,"linear","extrap");
end
w.data = new_data;
w.time = time - time(1);

new_data = [];
for i = 1:size(a.data, 1)
    new_data(i,:)=interp1(a.time,a.data(i,:),time,"linear","extrap");
end
a.data = new_data;
a.time = time - time(1);

new_data = [];
for i = 1:size(s.data, 1)
    new_data(i,:)=interp1(s.time,s.data(i,:),time,"linear","extrap");
end
s.data = new_data;
s.time = time - time(1);

new_data = [];
for i = 1:size(s_dot.data, 1)
    new_data(i,:)=interp1(s_dot.time,s_dot.data(i,:),time,"linear","extrap");
end
s_dot.data = new_data;
s_dot.time = time - time(1);

new_data = [];
for i = 1:size(root_link_position_odometry.data, 1)
    new_data(i,:)=interp1(root_link_position_odometry.time,root_link_position_odometry.data(i,:),time,"linear","extrap");
end
root_link_position_odometry.data = new_data;
root_link_position_odometry.time = time - time(1);

new_data = [];
for i = 1:size(root_link_linear_velocity_odometry.data, 1)
    new_data(i,:)=interp1(root_link_linear_velocity_odometry.time,root_link_linear_velocity_odometry.data(i,:),time,"linear","extrap");
end
root_link_linear_velocity_odometry.data = new_data;
root_link_linear_velocity_odometry.time = time - time(1);

new_data = [];
for i = 1:size(root_link_rpy_odometry.data, 1)
    new_data(i,:)=interp1(root_link_rpy_odometry.time,root_link_rpy_odometry.data(i,:),time,"linear","extrap");
end
root_link_rpy_odometry.data = new_data;
root_link_rpy_odometry.time = time - time(1);

new_data = [];
for i = 1:size(root_link_angular_velocity_odometry.data, 1)
    new_data(i,:)=interp1(root_link_angular_velocity_odometry.time,root_link_angular_velocity_odometry.data(i,:),time,"linear","extrap");
end
root_link_angular_velocity_odometry.data = new_data;
root_link_angular_velocity_odometry.time = time - time(1);

new_data = [];
for i = 1:size(fz_right_front.data, 1)
    new_data(i,:)=interp1(fz_right_front.time,fz_right_front.data(i,:),time,"linear","extrap");
end
fz_right_front.data = new_data;
fz_right_front.time = time - time(1);

new_data = [];
for i = 1:size(fz_right_rear.data, 1)
    new_data(i,:)=interp1(fz_right_rear.time,fz_right_rear.data(i,:),time,"linear","extrap");
end
fz_right_rear.data = new_data;
fz_right_rear.time = time - time(1);

new_data = [];
for i = 1:size(fz_left_front.data, 1)
    new_data(i,:)=interp1(fz_left_front.time,fz_left_front.data(i,:),time,"linear","extrap");
end
fz_left_front.data = new_data;
fz_left_front.time = time - time(1);

new_data = [];
for i = 1:size(fz_left_rear.data, 1)
    new_data(i,:)=interp1(fz_left_rear.time,fz_left_rear.data(i,:),time,"linear","extrap");
end
fz_left_rear.data = new_data;
fz_left_rear.time = time - time(1);

fz_right = struct();
fz_right.time = time - time(1);
fz_right.data = fz_right_rear.data + fz_right_front.data;

fz_left = struct();
fz_left.time = time - time(1);
fz_left.data = fz_left_rear.data + fz_left_front.data;

contacts = struct;
contacts.time = fz_left.time;
contacts.data = [fz_left.data>10.0; fz_right.data>10.0];

%% set measurements

gyro_readings.time = w.time';
gyro_readings.signals.values = w.data';
gyro_readings.signals.dimensions = size(w.data',2);

accelerometer_readings.time = a.time';
accelerometer_readings.signals.values = a.data';
accelerometer_readings.signals.dimensions = size(a.data',2);

encoders_readings.time = s.time';
encoders_readings.signals.values = s.data';
encoders_readings.signals.dimensions = size(s.data',2);

contact_detectors.time = contacts.time';
contact_detectors.signals.values = contacts.data';
contact_detectors.signals.dimensions = size(contacts.data',2);

%% Initial state
initial_R = [ 3.54426098e-04, -1.42279713e-01, -9.89826428e-01;
             -9.99999709e-01,  6.17845046e-04, -4.46879168e-04;
              6.75141195e-04,  9.89826299e-01, -1.42279453e-01];
initial_v = [-0.0002661753949265604, 0.00018369951951828929, -0.0001369472080044268]';
initial_p = [0.03659876587154774, -0.0069511769414090305, 0.8313749956263026]';
initial_dR = [4.703847884715562e-05, -0.08611573963250702, 1.0838781525079888e-08]';
initial_dL = [4.163336342344337e-17, 0.085, -1.249000902703301e-16]';
X_init = eye(7);
X_init(1:3,:) = [initial_R, initial_v, initial_p, initial_dR, initial_dL];

%% Set sample times 

% Don't change
EKF_SampleTime = 1/1000;

%% Injected Noise Parameters

% Set inital IMU biases
gyro_true_bias_init = [0;0;0];
accel_true_bias_init = [0;0;0];

% Set gyroscope noise std
gyro_true_noise_std = 0.00*ones(3,1); 
gyro_true_bias_noise_std = 0.000*ones(3,1);

% Set accelerometer noise std
accel_true_noise_std = 0.0*ones(3,1); 
accel_true_bias_noise_std = 0.000*ones(3,1);

% Landmark position measurement noise
landmark_true_noise_std = 0.00*ones(3,1);

% Position of landmark in world frame
% landmark_positions = [1; 0;0;0];
landmark_positions = [[1; 0;-1;0],... % [Landmark_ID; {W}_p_{WL}]
                      [2; 1;1;-0.5],...
                      [3; 2;-1;0.5]];
% landmark_positions = [[1; 0;0;0],... % [Landmark_ID; {W}_p_{WL}]
%                       [2; 1;2;3],...
%                       [3; 4;5;6],...
%                       [4; 7;8;9],...
%                       [5; -7;-8;-9],...
%                       [6; -4;-5;-6],...
%                       [7; -1;-2;-3]];
                  
landmark_measurement_frequency = 1/20;

%% Filter Parameters

% Enable bias estimation and measurement updates
static_bias_initialization = false;
ekf_update_enabled = true;
enable_kinematic_measurements = true;
enable_landmark_measurements = false;
enable_static_landmarks = false;

% Set inital IMU biases
gyro_bias_init = [0;0;0];
accel_bias_init = [0;0;0];

% Set gyroscope noise std
gyro_noise_std = 0.002*ones(3,1); 
gyro_bias_noise_std = 0.001*ones(3,1);

% Set accelerometer noise std
accel_noise_std = 0.04*ones(3,1); 
accel_bias_noise_std = 0.001*ones(3,1);

% Set contact and encoder noise std
contact_noise_std = 0.05*ones(3,1);
encoder_noise_std = deg2rad(0.5)*ones(encoders_readings.signals.dimensions,1); 

% Set landmark measurement noise std
landmark_noise_std = 0.1*ones(3,1);

% Priors
prior_base_pose_std = [0.01*ones(3,1); 0.01*ones(3,1)]; 
prior_base_velocity_std = 0.1*ones(3,1);
prior_contact_position_std = 1.0*ones(3,1);
prior_gyro_bias_std = 0.01*ones(3,1);
prior_accel_bias_std = 0.1*ones(3,1);
prior_forward_kinematics_std = 0.03*ones(3,1);



