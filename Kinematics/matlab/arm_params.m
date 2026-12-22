function P = arm_params()
%ARM_PARAMS  D-H lengths, joint limits and task layout of the 6-joint R-P-R-R-P-R arm
%   (telescopic forearm). Same numbers as robot.py, task.py and scene.py (lengths
%   measured from the Fusion 360 parts). Units: metres and radians.
P.D1 = 0.25;     % waist joint height (top of the base turntable)
P.A2 = 0.2215;   % column axis -> shoulder pin
P.A3 = 0.5972;   % upper arm, shoulder pin -> elbow pin
P.D5_MIN = 0.3702;  % telescopic forearm, elbow pin -> wrist pin, boom fully in
P.D5_MAX = 0.4702;  % ... boom fully out (100 mm stroke, 30 mm overlap kept)
P.GRIPPER_SCALE = 2.0;              % whole gripper scaled 2x about the wrist pin
P.A6 = 0.150 * P.GRIPPER_SCALE;     % wrist pin -> grip centre (0.30 m)

% D-H table, one row per joint: [a alpha d theta]   (standard D-H)
% Row 4 turns Z4 along the forearm so joint 5 (prismatic) slides along it;
% row 5 turns Z back to the pin direction; row 6 theta offset -90 deg makes
% q6 = 0 mean "gripper in line with the forearm".
P.DH = [0     0      P.D1  0;
        P.A2  pi/2   0     0;
        P.A3  0      0     0;
        0     pi/2   0     pi/2;
        0    -pi/2   0     0;
        P.A6  0      0    -pi/2];
P.types = {'revolute','prismatic','revolute','revolute','prismatic','revolute'};
P.N = 6;

P.LIMITS = [-pi        pi;          % q1 waist
             0.08      0.875;       % d2 lift
            -pi/2      deg2rad(150);% q3 shoulder
            -deg2rad(160) deg2rad(160); % q4 elbow
             P.D5_MIN  P.D5_MAX;    % d5 telescope
            -pi        pi];         % q6 wrist
P.Q_HOME = [0 0.45 deg2rad(60) deg2rad(-120) P.D5_MIN deg2rad(-30)];

% Inverse-kinematics posture score (robot.py posture_cost)
P.STROKE_WEIGHT = 0.2;   % keep both slides away from their end stops
P.BEND_WEIGHT = 0.6;     % keep the gripper close to in line with the forearm
P.ELBOW_MIN_Z = 0.30;    % elbow pin must stay this high above the floor [m]
P.WRIST_MIN_Z = 0.05;    % wrist pin must stay this high above the floor [m]

% ---- work cell (scene.py): objects, pick spots, shelf stations, jaws
P.CLEARANCE = 0.25;     % approach / retreat distance from pick and place points
P.GRASP_PITCH = 0;      % gripper level for every grasp (the cubbies have roofs)
P.SHELF_LIFT = 0.03;    % can carried this high above the cubby floor, then set down
P.PICK_CLEARANCE = 0.15;% open jaws stop this far in front of a can on the floor
P.PICK_DESCENT = 0.25;  % arm shaped this high above the can, then lowered by the lift only
% Three hazard cans: the Fusion can body (53 x 90 mm) scaled with the gripper.
P.OBJ_NAMES  = {'Flammable Can', 'Radioactive Can', 'Toxic Can'};
P.OBJ_WIDTH  = [1 1 1] * 0.053 * P.GRIPPER_SCALE;   % size the jaws close on
P.OBJ_HEIGHT = [1 1 1] * 0.090 * P.GRIPPER_SCALE;
P.OBJ_COLOUR = [0.839 0.153 0.157; 1.000 0.824 0.102; 0.486 0.800 0.180];  % stickers
P.CAN_BODY_COLOUR = [0.72 0.74 0.77];                % tin
P.SYMBOL_COLOUR = [0.05 0.05 0.05];                  % symbol + word
P.OBJ_PICK   = [1.18 -0.55; 1.30 0.00; 1.18 0.55];
P.OBJECTS = [P.OBJ_PICK, P.OBJ_HEIGHT(:)/2];          % object centres on the floor

% The shelf: my Fusion 360 bookcase (cad/shelf/Shelf_fusion.stl) scaled 2x like the
% cans, standing on the -X side with its open front (x = -1.00) facing the arm.
% One cubby per can, each on a different level. SHELF_CENTRE is where the can
% centre goes (0.13 m inside the front face), SHELF_HEIGHT is the cubby floor.
P.SHELF_NAMES  = {'Bottom Shelf', 'Middle Shelf', 'Top Shelf'};
P.SHELF_CENTRE = [-1.13 -0.60194; -1.13 -0.00194; -1.13 0.59806];
P.SHELF_HEIGHT = [0.03144 0.63144 1.23144];
% Shelf colours copied from the Fusion appearance (scene.py SHELF_COLOURS).
P.SHELF_COLOUR = struct('front', [0.420 0.263 0.094], ...  % dark brown front edges
                        'sides', [0.663 0.420 0.176], ...  % orange-wood cubby sides
                        'floors', [0.722 0.604 0.522], ... % light tan cubby floors
                        'outer', [0.769 0.604 0.424], ...  % tan outer panels and top
                        'sign', [0.431 0.439 0.439], ...   % grey sign plate
                        'letters', [0.722 0.196 0.227]);   % red "MDX Lab"
P.PICK_PAD = [1.24 0.0 0.35 1.40];                    % centre x, y, size x, y

% Gripper jaws: each turns about its pin (parallel to the wrist's Y axis).
% phi = opening angle: 0 = tips touching, JAW_OPEN = wide open,
% JAW_CLOSED(i) = jaws closed around object i.
P.JAW_PIVOT_L = [-0.0738 -0.013  0.03976] * P.GRIPPER_SCALE;   % in the Wrist (grip-centre) frame
P.JAW_PIVOT_R = [-0.0738 -0.013 -0.04001] * P.GRIPPER_SCALE;
P.JAW_OPEN = deg2rad(32);
P.JAW_CLOSED = deg2rad([15.8 15.8 15.8]);     % level grasp on the round can

% ---- colours of the arm (yellow and black, warm grey base, yellow column cap)
P.ARM_COLOUR = struct('Base', [0.40 0.38 0.35], 'Column', [0.12 0.12 0.12], 'Column_Cap', [1.00 0.78 0.05], ...
    'Carriage', [1.00 0.78 0.05], 'Upper_Arm', [1.00 0.78 0.05], ...
    'Forearm', [1.00 0.78 0.05], 'Boom', [0.93 0.72 0.05], 'Wrist', [0.10 0.10 0.10], ...
    'Jaw_L', [0.15 0.15 0.15], 'Jaw_R', [0.15 0.15 0.15]);
end
