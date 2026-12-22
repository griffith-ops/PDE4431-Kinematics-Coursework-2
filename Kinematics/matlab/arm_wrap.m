function a = arm_wrap(a)
%ARM_WRAP  Wrap angle(s) to [-pi, pi).
a = mod(a + pi, 2*pi) - pi;
end
