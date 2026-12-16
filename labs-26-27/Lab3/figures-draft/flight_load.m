function f = flight_load(file, exper)
%FLIGHT_LOAD  Load one logged flight, keep the tracking phase and replay w_hat.
%   Time is counted from "commands enabled". The final descent is removed
%   (cut 4 s before the height drops below 0.9 m).
%   The disturbance estimate is not logged, so the controller (tt_controller_self.m,
%   flown weights) is replayed on the logged states; it reproduces the logged
%   commands exactly.
m = load(file);
X = m.states.signals.values;  t = m.states.time(:);  D = m.trajectory_d;
on = find(m.on_off(:) > 0);  i0 = on(1);  i1 = on(end);
land = find(X(:,9) < 0.9 & (1:numel(t))' > i0 + round(10/0.03), 1);
if isempty(land), il = i1; else, il = land - round(4/0.03); end

kp = sqrt(0.25);  kd = sqrt(1 + 2*kp);  kw = 0.5;  adapt = 1 + (exper == 4);
xi = [0;0];  n = il - i0 + 1;  W = zeros(n,2);
for q = 1:n
    k = i0 + q - 1;  psi = X(k,3);
    Rz = [cos(psi) -sin(psi); sin(psi) cos(psi)];
    p = X(k,7:8)';  v = Rz*X(k,4:5)';
    s = kp*(p - D(1:2,k)) + kd*(v - D(4:5,k));
    if adapt == 1, W(q,:) = xi'; dw = kw*s; else, W(q,:) = (Rz*xi)'; dw = kw*(Rz'*s); end
    xi = xi + (t(min(k+1,numel(t))) - t(k))*dw;
end
r = i0:il;
f.t = t(r) - t(i0);
f.x = X(r,7);  f.y = X(r,8);  f.h = X(r,9);  f.psi = X(r,3);
f.xd = D(1,r)';  f.yd = D(2,r)';  f.psid = D(10,r)';
f.w_inert = W;                                   % estimate in the inertial frame
f.w_body = [cos(f.psi).*W(:,1) + sin(f.psi).*W(:,2), -sin(f.psi).*W(:,1) + cos(f.psi).*W(:,2)];
f.name = file;
end
