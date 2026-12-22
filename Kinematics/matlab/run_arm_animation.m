%% run_arm_animation.m
% PDE4431 CW2 - 6-joint R-P-R-R-P-R lift-arm with a telescopic forearm, drawn
% with the Fusion 360 parts,
% doing the full pick-and-place task: three objects from the pick pad on the
% floor into three cubbies of my Fusion 360 shelf, each on a different level.
% The objects are three hazard cans (flammable, radioactive, toxic).
%
% HOW TO RUN
%   1. Needs MATLAB R2020b or newer with the Robotics System Toolbox
%      (Home tab > Add-Ons > check "Robotics System Toolbox" is installed).
%      Arm colours need R2025a or newer (older releases draw the arm grey).
%   2. Open this file in MATLAB and press Run (F5). MATLAB may ask to
%      "Change Folder": click it, the script has to run from this folder.
%   3. A 3D window opens and the arm does the whole task. You can rotate the
%      view with the mouse while it plays.
%
% WHAT IS IN THIS FOLDER
%   arm_params.m          D-H table, joint limits, objects, shelves, jaws, colours
%   arm_fk.m              forward kinematics (D-H matrices)
%   arm_ik.m              inverse kinematics (closed form + lift and telescope search)
%   arm_build_task.m      the full pick-and-place joint trajectory + jaw angles
%   meshes_mm/            the Fusion parts in mm, origin on each D-H frame
%                         (Forearm split into sleeve + Boom; Wrist into Wrist + Jaw_L + Jaw_R)
%   meshes_m/             the same parts already scaled to metres (older MATLAB)
%   scene/                cans (cad/make_cans.py) and the placed shelf (scene.py), metres
%
% The maths files are a line-by-line port of robot.py, task.py and scene.py and
% give the same joint values as the Python simulation (checked to 1e-14 rad).

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
addpath(here);

%% Settings you can change
FRAME_STEP     = 2;      % draw every 2nd frame (1 = every frame, slower but smoother)
RECORD_VIDEO   = false;  % true = also save the animation as arm_task.mp4
SHOW_FRAMES    = 'off';  % 'on' draws the D-H coordinate frames on every body
PLAYBACK_SPEED = 1.0;    % 1 = real time, 0.5 = half speed (slower), 2 = double speed

%% 1. Robot parameters and the task trajectory
P = arm_params();
T = arm_build_task(P, 30, 1.0);          % 30 frames per second, normal speed
N = size(T.q, 1);
fprintf('Task trajectory: %d frames (%.1f s at 30 fps)\n', N, N/30);
% Full configuration for the rigidBodyTree: 6 arm joints + 2 jaw joints.
% The left jaw turns by -phi and the right jaw by +phi to open.
Qfull = [T.q, -T.jaw, T.jaw];

%% 2. Build the rigidBodyTree from the D-H table and hang an STL on each body
% Each STL was moved so that its origin and axes ARE its standard D-H frame {i}
% (far-end pin of the link), so addVisual needs no extra transform.
robot = rigidBodyTree('DataFormat', 'row', 'MaxNumBodies', 11);
bodyNames = {'Column', 'Carriage', 'Upper_Arm', 'Forearm', 'Boom', 'Wrist'};

base = rigidBody('Base');                  % fixed base plate + turntable
base.Joint = rigidBodyJoint('Base_fixed', 'fixed');
add_mesh(base, 'Base', here, P);
addBody(robot, base, robot.BaseName);

parentName = 'Base';
for i = 1:6
    % MATLAB's 'dh' option ignores the theta column of a revolute joint (theta is
    % the joint variable), so a fixed theta offset (rows 4 and 6) goes on a small
    % fixed body in front of the joint. A turn about Z before or after the joint's
    % own turn about Z is the same thing, so the result is exactly the D-H row.
    if strcmp(P.types{i}, 'revolute') && P.DH(i, 4) ~= 0
        off = rigidBody(sprintf('J%d_offset', i));
        offJnt = rigidBodyJoint(sprintf('J%d_offset_fixed', i), 'fixed');
        c = cos(P.DH(i, 4)); s = sin(P.DH(i, 4));
        setFixedTransform(offJnt, [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1]);
        off.Joint = offJnt;
        addBody(robot, off, parentName);
        parentName = off.Name;
    end
    body = rigidBody(bodyNames{i});
    jnt = rigidBodyJoint(sprintf('J%d', i), P.types{i});
    jnt.HomePosition = P.Q_HOME(i);        % set before the limits (must lie inside them)
    jnt.PositionLimits = P.LIMITS(i, :);
    dhRow = P.DH(i, :);
    if strcmp(P.types{i}, 'revolute'), dhRow(4) = 0; end   % offset already applied
    setFixedTransform(jnt, dhRow, 'dh');   % row = [a alpha d theta]
    body.Joint = jnt;
    add_mesh(body, bodyNames{i}, here, P);
    if strcmp(bodyNames{i}, 'Column'), add_mesh(body, 'Column_Cap', here, P); end   % yellow cap
    addBody(robot, body, parentName);
    parentName = bodyNames{i};
end

% Gripper jaws: two extra bodies on the Wrist, each turning about its own pin.
% They are not part of the D-H chain (they do not move the grip centre).
jawNames = {'Jaw_L', 'Jaw_R'}; jawPivots = {P.JAW_PIVOT_L, P.JAW_PIVOT_R};
for j = 1:2
    body = rigidBody(jawNames{j});
    jnt = rigidBodyJoint([jawNames{j} '_pin'], 'revolute');
    jnt.JointAxis = [0 1 0];
    jnt.PositionLimits = [-pi/2 pi/2];
    Tp = eye(4); Tp(1:3, 4) = jawPivots{j}';
    setFixedTransform(jnt, Tp);
    body.Joint = jnt;
    add_mesh(body, jawNames{j}, here, P);
    addBody(robot, body, 'Wrist');
end
showdetails(robot);

%% 3. Self-check: rigidBodyTree must agree with our own D-H forward kinematics
worst = 0;
for k = round(linspace(1, N, 25))
    F = arm_fk(T.q(k, :), P);
    Tg = getTransform(robot, Qfull(k, :), 'Wrist');
    worst = max(worst, norm(Tg(1:3, 4) - F(1:3, 4, 7)));
end
fprintf('rigidBodyTree vs D-H forward kinematics: worst difference %.2e m\n', worst);
if worst > 1e-6
    warning('rigidBodyTree and arm_fk disagree - check the D-H rows in arm_params.m');
end

%% 4. Scene: floor, pick pad, shelf and objects
fig = figure('Name', 'PDE4431 CW2 - Industrial Manipulator Kinematics Modelling', 'Color', 'w', ...
             'Position', [80 80 1100 820]);
try fig.Theme = 'light'; catch, end        % R2025a+: keep a white background in dark mode
ax = show(robot, Qfull(1, :), 'Frames', SHOW_FRAMES, 'PreservePlot', false);
hold(ax, 'on');
LIMS = [-1.3 1.6; -1.2 1.2; 0 2.1];
set_view(ax, LIMS);
ax.Color = 'w';
title(ax, 'Industrial Manipulator Kinematics Modelling');

patch(ax, 'XData', [-1.2 1.2 1.2 -1.2], 'YData', [-1.2 -1.2 1.2 1.2], ...
      'ZData', [0 0 0 0], 'FaceColor', [0.93 0.93 0.93], 'EdgeColor', 'none');
pp = P.PICK_PAD;                            % dark pick pad with a yellow edge
patch(ax, 'XData', pp(1) + [-1 1 1 -1]*pp(3)/2, 'YData', pp(2) + [-1 -1 1 1]*pp(4)/2, ...
      'ZData', [1 1 1 1]*0.001, 'FaceColor', [0.30 0.30 0.30], ...
      'EdgeColor', [1 0.78 0.05], 'LineWidth', 2);

% The shelf (my Fusion 360 bookcase, scaled 2x, open front facing the arm),
% one STL per colour (as in Fusion), already placed in world coordinates by scene.py.
shelfParts = fieldnames(P.SHELF_COLOUR);
for k = 1:numel(shelfParts)
    draw_stl(ax, fullfile(here, 'scene', ['shelf_' shelfParts{k} '.stl']), ...
             P.SHELF_COLOUR.(shelfParts{k}));
end
placePts = zeros(3, 3);
for s = 1:3
    c = P.SHELF_CENTRE(s, :); h = P.SHELF_HEIGHT(s);
    text(ax, c(1) + 0.14, c(2), h + 0.45, sprintf('%s (%.2f m)', P.SHELF_NAMES{s}, h), ...
         'HorizontalAlignment', 'center', 'FontWeight', 'bold');
    placePts(s, :) = [c, h + P.OBJ_HEIGHT(s)/2];
end

% Cans: each is three meshes (tin body, coloured sticker, black symbol + word),
% made by cad/make_cans.py. Each starts turned so its stickers face the arm's
% plane and the jaws close on its plain sides (yaw = waist angle at its pick spot).
objPos = P.OBJECTS;
objYaw = atan2(objPos(:, 2), objPos(:, 1));
partNames = {'body', 'sticker', 'symbol'};
objV0 = cell(3, 3); objs = gobjects(3, 3);
for m = 1:3
    colours = [P.CAN_BODY_COLOUR; P.OBJ_COLOUR(m, :); P.SYMBOL_COLOUR];
    for p = 1:3
        TR = stlread(fullfile(here, 'scene', sprintf('can%d_%s.stl', m, partNames{p})));
        objV0{m, p} = TR.Points;
        objs(m, p) = patch(ax, 'Faces', TR.ConnectivityList, ...
                           'Vertices', place_obj(objV0{m, p}, objPos(m, :), objYaw(m)), ...
                           'FaceColor', colours(p, :), 'EdgeColor', 'none', ...
                           'FaceLighting', 'gouraud');
    end
end
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
caption = text(ax, 0, 0, 0, '', 'Units', 'normalized', 'Position', [0.02 0.04 0], ...
               'FontSize', 12, 'FontWeight', 'bold', 'Color', [0 0 0.5]);

% FastUpdate (R2020b+) redraws the meshes in place, which is much faster.
fast = true;
try
    show(robot, Qfull(1, :), 'Parent', ax, 'PreservePlot', false, 'FastUpdate', true, ...
         'Frames', SHOW_FRAMES);
catch
    fast = false;
end

if RECORD_VIDEO
    vw = VideoWriter(fullfile(here, 'arm_task.mp4'), 'MPEG-4');
    vw.FrameRate = 30 / FRAME_STEP;
    open(vw);
end

%% 5. Animate
clock0 = tic;
for k = [1:FRAME_STEP:N, N]
    if ~isvalid(fig), break; end           % window closed by the user
    qf = Qfull(k, :);
    if fast
        show(robot, qf, 'Parent', ax, 'PreservePlot', false, 'FastUpdate', true, ...
             'Frames', SHOW_FRAMES);
    else
        show(robot, qf, 'Parent', ax, 'PreservePlot', false, 'Frames', SHOW_FRAMES);
    end
    set_view(ax, LIMS);

    carry = T.carry(k);
    for m = 1:3
        if T.placed(k, m) && carry ~= m
            objPos(m, :) = placePts(m, :);     % object sits in its cubby
        end
    end
    if carry > 0                               % object travels with the grip centre
        Tg = getTransform(robot, qf, 'Wrist');
        objPos(carry, :) = Tg(1:3, 4)';
        objYaw(carry) = T.q(k, 1);             % and turns with the waist
    end
    for m = 1:3
        for p = 1:3
            objs(m, p).Vertices = place_obj(objV0{m, p}, objPos(m, :), objYaw(m));
        end
    end
    caption.String = T.label{k};
    drawnow;
    wait = (k-1)/30/PLAYBACK_SPEED - toc(clock0);   % keep to real time
    if wait > 0, pause(wait); end
    if RECORD_VIDEO, writeVideo(vw, getframe(fig)); end
end
if RECORD_VIDEO, close(vw); fprintf('Saved %s\n', fullfile(here, 'arm_task.mp4')); end

%% 6. Joint values over the whole task (useful for the report)
t = (0:N-1)' / 30;
figure('Name', 'Joint trajectories', 'Color', 'w');
subplot(3, 1, 1);
plot(t, rad2deg(T.q(:, [1 3 4 6])), 'LineWidth', 1.2); grid on;
ylabel('angle [deg]'); legend('q1 waist', 'q3 shoulder', 'q4 elbow', 'q6 wrist', ...
                             'Location', 'eastoutside');
title('Full pick-and-place task');
subplot(3, 1, 2);
plot(t, T.q(:, [2 5]), 'LineWidth', 1.2); grid on;
ylabel('slides [m]'); legend('d2 lift', 'd5 telescope', 'Location', 'eastoutside');
subplot(3, 1, 3);
plot(t, rad2deg(T.jaw), 'k', 'LineWidth', 1.2); grid on;
xlabel('time [s]'); ylabel('jaw opening [deg]'); legend('jaws', 'Location', 'eastoutside');

%% ---------------------------------------------------------------- helpers
function add_mesh(body, name, here, P)
% R2024b and newer can scale a mesh, so use the mm file x 0.001.
% Older releases cannot, so use the copy that is already in metres.
% R2025a and newer also take a colour (yellow / black from arm_params.m).
mmFile = fullfile(here, 'meshes_mm', [name '.stl']);
mFile  = fullfile(here, 'meshes_m',  [name '.stl']);
colour = P.ARM_COLOUR.(name);
try
    if verLessThan('matlab', '24.2'), error('old release'); end
    mesh = {mmFile, [0.001 0.001 0.001]};
catch
    mesh = mFile;
end
try
    addVisual(body, 'Mesh', mesh, eye(4), 'FaceColor', colour);
catch
    addVisual(body, 'Mesh', mesh);          % release without colour support
end
end

function draw_stl(ax, file, colour)
TR = stlread(file);
patch(ax, 'Faces', TR.ConnectivityList, 'Vertices', TR.Points, 'FaceColor', colour, ...
      'EdgeColor', 'none', 'FaceLighting', 'gouraud');
end

function V = place_obj(V0, p, yaw)
% Turn an object mesh by yaw about the vertical and move its centre to p.
c = cos(yaw); s = sin(yaw);
V = V0 * [c s 0; -s c 0; 0 0 1] + p;
end

function set_view(ax, L)
xlim(ax, L(1, :)); ylim(ax, L(2, :)); zlim(ax, L(3, :));
daspect(ax, [1 1 1]);
end
