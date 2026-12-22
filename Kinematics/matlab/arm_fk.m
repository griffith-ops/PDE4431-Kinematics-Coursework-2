function F = arm_fk(q, P)
%ARM_FK  Forward kinematics. F(:,:,1) is the base frame, F(:,:,i+1) is frame {i}.
%   F(1:3,4,7) is the grip centre.
n = size(P.DH, 1);
F = zeros(4,4,n+1); T = eye(4); F(:,:,1) = T;
for i = 1:n
    a = P.DH(i,1); al = P.DH(i,2); d = P.DH(i,3); th = P.DH(i,4);
    if strcmp(P.types{i}, 'revolute'), th = th + q(i); else, d = d + q(i); end
    T = T * dh_matrix(th, d, a, al);
    F(:,:,i+1) = T;
end
end

function A = dh_matrix(th, d, a, al)
ct = cos(th); st = sin(th); ca = cos(al); sa = sin(al);
A = [ct -st*ca  st*sa a*ct;
     st  ct*ca -ct*sa a*st;
     0   sa     ca    d;
     0   0      0     1];
end
