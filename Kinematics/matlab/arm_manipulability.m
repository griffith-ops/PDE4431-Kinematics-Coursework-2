function w = arm_manipulability(q, P, F)
%ARM_MANIPULABILITY  Yoshikawa index sqrt(det(Jv*Jv')) of the translational Jacobian.
if nargin < 3, F = arm_fk(q, P); end
n = size(P.DH, 1);
pe = F(1:3,4,n+1); Jv = zeros(3,n);
for i = 1:n
    z = F(1:3,3,i); p = F(1:3,4,i);
    if strcmp(P.types{i}, 'revolute'), Jv(:,i) = cross(z, pe - p); else, Jv(:,i) = z; end
end
w = sqrt(max(det(Jv * Jv'), 0));
end
