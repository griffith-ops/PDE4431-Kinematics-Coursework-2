function ok = arm_within_limits(q, LIM)
tol = 1e-9;
ok = all(q(:) >= LIM(:,1) - tol) && all(q(:) <= LIM(:,2) + tol);
end
