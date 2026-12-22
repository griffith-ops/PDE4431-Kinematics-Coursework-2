function T = arm_build_task(P, fps, speed)
%ARM_BUILD_TASK  Full pick-and-place sequence (port of task.build_full_task).
%   T.q      N x 6 joint values, one row per animation frame
%   T.carry  N x 1 index of the can in the gripper (0 = none)
%   T.placed N x 3 true once can k sits in its cubby
%   T.label  N x 1 cell array of captions
%   T.grip   N x 1 jaw state, 0 = open .. 1 = closed on object T.obj (0 = none)
%   T.jaw    N x 1 jaw opening angle phi [rad]
if nargin < 2, fps = 30; end
if nargin < 3, speed = 1; end
nA = fix(1.3 / speed * fps);  nG = fix(0.6 / speed * fps);
up = [0 0 P.CLEARANCE];
T.q = zeros(0,6); T.carry = zeros(0,1); T.placed = false(0,3); T.label = {};
T.grip = zeros(0,1); T.obj = zeros(0,1);
q = P.Q_HOME; placed = false(1,3);

for i = 1:3
    pick = P.OBJECTS(i,:);
    place = [P.SHELF_CENTRE(i,:), P.SHELF_HEIGHT(i) + P.OBJ_HEIGHT(i)/2];
    tag = P.OBJ_NAMES{i}; shelf = P.SHELF_NAMES{i};
    % The gripper is level and points straight away from the column (radially),
    % so every approach and retreat is a straight line along the radius.
    uPick = [pick(1:2) / norm(pick(1:2)), 0];
    uPlace = [place(1:2) / norm(place(1:2)), 0];
    prePick = pick - P.PICK_CLEARANCE * uPick;       % in front of the can
    lift = [0 0 P.SHELF_LIFT];
    prePlace = place + lift - P.CLEARANCE * uPlace;  % in front of the cubby

    % Choose the posture for can height first, then shape the shoulder, elbow,
    % telescope and wrist into it PICK_DESCENT higher up, where the arm is well
    % clear of the floor. The column then lowers the whole arm, which keeps its
    % shape, straight down to can height (a pure lift move).
    drop = [0 0 P.PICK_DESCENT];
    qLow = solve_wp(prePick, q, 0, P, P.PICK_DESCENT);
    qHigh = qLow; qHigh(2) = qHigh(2) + P.PICK_DESCENT;
    if i == 1
        seg = joint_move(q, qHigh, move_frames(q, qHigh, fps, speed));
    else    % leaving the previous cubby: turn the waist away first
        seg = shelf_move(q, qHigh, fps, speed, false);
    end
    T = add(T, seg, 0, placed, [tag ': shape arm above can']);
    seg = cartesian_move(qHigh, prePick + drop, prePick, nA, P);
    T = add(T, seg, 0, placed, [tag ': lower on column to can height']); q = seg(end,:);
    seg = cartesian_move(q, prePick, pick, nA, P);
    T = add(T, seg, 0, placed, [tag ': straight-line approach to can']); q = seg(end,:);
    T = add(T, repmat(q, nG, 1), 0, placed, [tag ': close gripper'], 'close', i);
    seg = cartesian_move(q, pick, pick + up, nA, P);
    T = add(T, seg, i, placed, [tag ': lift can'], 1, i); q = seg(end,:);
    qa = solve_wp(prePlace, q, P.SHELF_LIFT, P);
    T = add(T, shelf_move(q, qa, fps, speed, true), i, placed, [tag ': carry to ' shelf], 1, i);
    q = qa;
    seg = cartesian_move(q, prePlace, place + lift, nA, P);
    T = add(T, seg, i, placed, [tag ': slide into ' shelf], 1, i); q = seg(end,:);
    seg = cartesian_move(q, place + lift, place, nG, P);
    T = add(T, seg, i, placed, [tag ': set down on ' shelf], 1, i); q = seg(end,:);
    placed(i) = true;
    T = add(T, repmat(q, nG, 1), 0, placed, [tag ': open gripper - placed'], 'open', i);
    seg = cartesian_move(q, place, place - P.CLEARANCE * uPlace, nA, P);
    T = add(T, seg, 0, placed, [tag ': retreat out of ' shelf]); q = seg(end,:);
end
T = add(T, shelf_move(q, P.Q_HOME, fps, speed, false), 0, placed, 'Task complete - return home');
T.jaw = repmat(P.JAW_OPEN, size(T.q,1), 1);
held = T.obj > 0;
T.jaw(held) = P.JAW_OPEN + T.grip(held) .* (P.JAW_CLOSED(T.obj(held))' - P.JAW_OPEN);
end

% ------------------------------------------------------------------ helpers
function T = add(T, qs, carry, placed, label, grip, obj)
% grip: omitted = jaws open, a number = held there, 'close' / 'open' = smooth ramp
if nargin < 6, grip = 0; obj = 0; end
n = size(qs,1);
if ischar(grip)
    g = quintic(n);
    if strcmp(grip, 'open'), g = 1 - g; end
else
    g = repmat(grip, n, 1);
end
T.grip = [T.grip; g];
T.obj = [T.obj; repmat(obj, n, 1)];
T.q = [T.q; qs];
T.carry = [T.carry; repmat(carry, n, 1)];
T.placed = [T.placed; repmat(placed, n, 1)];
T.label = [T.label; repmat({caps(label)}, n, 1)];
end

function out = caps(txt)
% Start every word with a capital letter (the rest is left as it is).
w = strsplit(txt, ' ');
for k = 1:numel(w)
    if ~isempty(w{k}), w{k}(1) = upper(w{k}(1)); end
end
out = strjoin(w, ' ');
end

function s = quintic(n)
% Quintic time scaling: zero velocity and acceleration at both ends.
t = linspace(0, 1, max(n, 2))';
s = 10*t.^3 - 15*t.^4 + 6*t.^5;
end

function qs = joint_move(q0, q1, n)
dq = q1 - q0;            % no wrap-around: the waist and wrist stops are at +-180 deg
qs = q0 + quintic(n) * dq;
end

function qs = cartesian_move(q0, p0, p1, n, P)
% Straight-line move of the grip centre, gripper level. Purely vertical moves use
% the lift only.
dp = p1 - p0; s = quintic(n);
lift = zeros(1, 6); lift(2) = dp(3);
if all(abs(dp(1:2)) <= 1e-8) && arm_within_limits(q0 + lift, P.LIMITS) && floor_ok(q0 + lift, P)
    qs = q0 + s * lift;
    return
end
qs = zeros(numel(s), 6); q = q0;
for k = 1:numel(s)
    p = p0 + s(k) * dp;
    qn = arm_ik(p, P, P.GRASP_PITCH, q, 21, 5.0, 0.04, [], 9, 0.02);
    if isempty(qn), qn = arm_ik(p, P, P.GRASP_PITCH, q, 81, 5.0); end
    if isempty(qn), error('Point [%g %g %g] is unreachable', p); end
    qs(k,:) = qn; q = qn;
end
end

function ok = floor_ok(q, P)
% Elbow and wrist pins (and so the whole forearm) above the floor.
F = arm_fk(q, P);
ok = F(3,4,4) >= P.ELBOW_MIN_Z && F(3,4,6) >= P.WRIST_MIN_Z;
end

function qs = shelf_move(q0, q1, fps, speed, intoShelf)
% Joint move to (intoShelf = true) or away from (false) a pose in front of a cubby.
% The arm changes shape while still turned 35 deg away from the shelf, and only the
% waist turns for the last (or first) 35 deg, so the gripper keeps its distance from
% the column and cannot swing into the shelf front.
turn = deg2rad(35);
d = q1(1) - q0(1);
if abs(d) <= turn
    qs = joint_move(q0, q1, move_frames(q0, q1, fps, speed));
    return
end
if intoShelf
    qMid = q1; qMid(1) = q1(1) - sign(d) * turn;
else
    qMid = q0; qMid(1) = q0(1) + sign(d) * turn;
end
a = joint_move(q0, qMid, move_frames(q0, qMid, fps, speed));
b = joint_move(qMid, q1, move_frames(qMid, q1, fps, speed));
qs = [a; b(2:end,:)];
end

function n = move_frames(q0, q1, fps, speed)
dq = abs(arm_wrap(q1 - q0));
dq([2 5]) = abs(q1([2 5]) - q0([2 5])) * 3;     % ~0.23 m/s for the two slides
n = fix(max(1.5, max(dq) / deg2rad(40)) / speed * fps);
end

function q = solve_wp(p, qPrev, liftMargin, P, topMargin)
% IK for a waypoint, keeping d2 at least liftMargin above the bottom of its stroke
% so the following vertical approach / retreat can be done by the lift alone.
% topMargin keeps d2 that far below the top of its stroke, so the same posture can
% first be reached that much higher up.
if nargin < 5, topMargin = 0; end
q = [];
if liftMargin > 0 || topMargin > 0
    LIM = P.LIMITS; LIM(2,1) = LIM(2,1) + liftMargin; LIM(2,2) = LIM(2,2) - topMargin;
    q = arm_ik(p, P, P.GRASP_PITCH, qPrev, 81, 0.05, [], LIM);
end
if isempty(q), q = arm_ik(p, P, P.GRASP_PITCH, qPrev, 81, 0.05); end
if isempty(q), error('Point [%g %g %g] is unreachable', p); end
end
