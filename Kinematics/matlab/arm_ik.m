function best = arm_ik(target, P, pitch, qPrev, nSamples, contW, d2Window, LIM, n5Samples, d5Window)
%ARM_IK  Inverse kinematics for the redundant R-P-R-R-P-R arm (port of robot.py).
%   The task fixes x, y, z and tool pitch (4 numbers) but the arm has 6 joints, so
%   the lift d2 and the telescope d5 are both free. We sample a grid of (d2, d5),
%   solve the other joints in closed form, drop solutions outside the limits or
%   with the elbow too near the floor, and keep the one with the best
%       manipulability - stroke term - bend term - contW * |q - qPrev|.
%   Returns [] if the target cannot be reached.
if nargin < 3 || isempty(pitch),     pitch = 0;      end
if nargin < 4,                       qPrev = [];     end
if nargin < 5 || isempty(nSamples),  nSamples = 81;  end
if nargin < 6 || isempty(contW),     contW = 0;      end
if nargin < 7,                       d2Window = [];  end
if nargin < 8 || isempty(LIM),       LIM = P.LIMITS; end
if nargin < 9 || isempty(n5Samples), n5Samples = 11; end
if nargin < 10,                      d5Window = [];  end
d2s = grid(LIM(2,:), nSamples, d2Window, qPrev, 2);
d5s = grid(LIM(5,:), n5Samples, d5Window, qPrev, 5);
rev = [1 3 4 6];
best = []; bestCost = -inf;
for d2 = d2s
    for d5 = d5s
        for elbowUp = [true false]
            q = ik_given_prismatics(target, d2, d5, pitch, elbowUp, P);
            if isempty(q) || ~arm_within_limits(q, LIM), continue; end
            F = arm_fk(q, P);
            if F(3,4,4) < P.ELBOW_MIN_Z || F(3,4,6) < P.WRIST_MIN_Z, continue; end
            cost = posture_cost(q, P, F);
            if ~isempty(qPrev) && contW > 0
                dq = q - qPrev;
                dq(rev) = arm_wrap(dq(rev));
                cost = cost - contW * norm(dq);
            end
            if cost > bestCost, best = q; bestCost = cost; end
        end
    end
end
end

function v = grid(lim, n, window, qPrev, idx)
lo = lim(1); hi = lim(2);
if ~isempty(window) && ~isempty(qPrev)
    lo = max(lo, qPrev(idx) - window); hi = min(hi, qPrev(idx) + window);
end
v = linspace(lo, hi, n);
end

function c = posture_cost(q, P, F)
% manipulability - STROKE_WEIGHT*(distance from mid-stroke)^2 - BEND_WEIGHT*(bend/90deg)^2
lo = P.LIMITS([2 5], 1)'; hi = P.LIMITS([2 5], 2)';
u = (q([2 5]) - (lo + hi) / 2) ./ ((hi - lo) / 2);
bend = abs(arm_wrap(q(6)));
c = arm_manipulability(q, P, F) - P.STROKE_WEIGHT * mean(u.^2) ...
    - P.BEND_WEIGHT * (bend / (pi/2))^2;
end

function q = ik_given_prismatics(target, d2, d5, pitch, elbowUp, P)
% Closed-form IK when the lift d2 and the telescope d5 are fixed: the forearm is
% then a link of length d5 and the shoulder/elbow are a planar 2-link arm.
x = target(1); y = target(2); z = target(3);
q1 = atan2(y, x);
r  = hypot(x, y) - P.A2;
rw = r - P.A6 * cos(pitch);
zw = z - P.A6 * sin(pitch);
h  = zw - (P.D1 + d2);
c4 = (rw^2 + h^2 - P.A3^2 - d5^2) / (2 * P.A3 * d5);
if abs(c4) > 1, q = []; return; end
q4 = acos(min(max(c4, -1), 1));
if elbowUp, q4 = -q4; end
q3 = atan2(h, rw) - atan2(d5 * sin(q4), P.A3 + d5 * cos(q4));
q6 = arm_wrap(pitch - q3 - q4);
q = [q1, d2, arm_wrap(q3), q4, d5, q6];
end
