% MAKE_FIGS  Draft figures for Lab 3 (simulation with the flown weights + flight data).
% Plain MATLAB look on purpose: default colours, boxed legends, grid on, no titles.
here = fileparts(mfilename('fullpath'));  out = fullfile(here,'figs');  if ~isfolder(out), mkdir(out); end
addpath(here);
S = load(fullfile(here,'sims.mat'));  R = S.res;
sim = @(name) R(strcmp({R.name}, name));
dat = [fullfile(here,'..','DevKit_Lab3','ARDroneSimulinkDevKit_V1.1','data') filesep];
F1 = flight_load([dat 'Ex1_24_11.mat'],1);
F2 = flight_load([dat 'Ex2_24_11.mat'],2);
F3 = flight_load([dat 'Ex3_10_12.mat'],3);
F4 = flight_load([dat 'Ex4_10_12.mat'],4);
F5 = flight_load([dat 'Ex5_10_12_1.mat'],5);

c1 = [0 0.4470 0.7410];  c2 = [0.8500 0.3250 0.0980];  c3 = [0.9290 0.6940 0.1250];
c5 = [0.4660 0.6740 0.1880];  lw = 0.75;  fs = 10;
% roles: flight = blue (the colour seen most), simulation = orange, reference = yellow
rel = @(r) r.t - r.TEN;                       % time since commands enabled
errn = @(r) hypot(r.S(:,7)-r.D(:,1), r.S(:,8)-r.D(:,2));
ferr = @(f) hypot(f.x-f.xd, f.y-f.yd);
pitch_per_unit = 0.4082;
%% Fig 2 - straight line (simulation + flight)
b = sim('line_nodist_adapt');
xf = F1.x - F1.xd(1);                                   % flight, counted from the start position
w = [16 20];                                            % zoom window (s)
fig = figure('Visible','off'); fig.UserData = 12;
ax = subplot(2,1,1); hold on
plot(rel(b), b.D(:,1),'Color',c3,'LineWidth',lw);
plot(rel(b), b.S(:,7),'Color',c2,'LineWidth',lw);
plot(F1.t, xf,'Color',c1,'LineWidth',lw);
rectangle('Position',[w(1) 1.5 diff(w) 0.6],'EdgeColor','k');
xlim([0 30]); ylabel('Position x (m)'); style(ax)
legend('Reference','Simulation','Flight','Location','northwest');
p = ax.Position;
ia = axes('Position',[p(1)+0.60*p(3), p(2)+0.10*p(4), 0.37*p(3), 0.40*p(4)]); hold on
plot(rel(b), b.D(:,1),'Color',c3,'LineWidth',lw);
plot(rel(b), b.S(:,7),'Color',c2,'LineWidth',lw);
plot(F1.t, xf,'Color',c1,'LineWidth',lw);
xlim(w); ylim([1.5 2.1]); style(ia); set(ia,'FontSize',8);
ax = subplot(2,1,2); hold on
plot(rel(b), b.S(:,7)-b.D(:,1),'Color',c2,'LineWidth',lw);
plot(F1.t, F1.x-F1.xd,'Color',c1,'LineWidth',lw);
xlim([0 30]); xlabel('Time since commands enabled (s)'); ylabel('Along-track error x - x_d (m)'); style(ax)
save_fig(fig,out,'fig2_line_estimator');

%% Fig 3 - circle, three variants (simulation + flight): XY path and error
cases = {sim('circ_const'), F2, 'Constant yaw';
         sim('circ_ctr_nodist_exp3'), F3, 'Yaw to centre, inertial estimator';
         sim('circ_ctr_nodist_exp4'), F4, 'Yaw to centre, body estimator'};
names = {'fig3a_circle_const_yaw','fig3b_circle_yaw_centre_inertial','fig3c_circle_yaw_centre_body'};
for i = 1:3
    a = cases{i,1}; f = cases{i,2};
    fig = figure('Visible','off'); fig.UserData = [17 8.5];
    ax = axes('Position',[0.08 0.16 0.36 0.78]); hold on
    k = a.t>a.TEN;
    plot(a.D(k,1), a.D(k,2),'Color',c3,'LineWidth',lw);
    plot(a.S(k,7),a.S(k,8),'Color',c2,'LineWidth',lw);
    plot(f.x,f.y,'Color',c1,'LineWidth',lw);
    axis equal; xlim([-0.4 2.4]); ylim([-1.4 1.4]); xlabel('x (m)'); ylabel('y (m)'); style(ax)
    legend('Reference','Simulation','Flight','Location','northeast','FontSize',8);
    ax = axes('Position',[0.55 0.16 0.42 0.78]); hold on
    plot(rel(a),errn(a),'Color',c2,'LineWidth',lw); plot(f.t,ferr(f),'Color',c1,'LineWidth',lw);
    xlim([0 70]); ylim([0 0.3]); xlabel('Time since commands enabled (s)'); ylabel('Position error (m)'); style(ax)
    loc = 'northeast'; if i == 3, loc = 'northwest'; end
    legend('Simulation','Flight','Location',loc);
    save_fig(fig,out,names{i});
end

%% Fig 4 - yaw on the circle (yaw to the centre) and tilt commands (constant yaw)
a = sim('circ_ctr_nodist_exp3'); k = a.t >= a.TEN;
m = load([dat 'Ex2_24_11.mat']);
i0 = find(m.on_off(:) > 0, 1); n = numel(F2.t); U = m.ref(i0:i0+n-1,:);   % [w_r dpsi_r theta_r phi_r]
fig = figure('Visible','off'); fig.UserData = [17 6.5];
ax = axes('Position',[0.08 0.19 0.38 0.76]); hold on
ta = rel(a);
plot(ta(k), rad2deg(unwrap(a.psid(k))),'Color',c3,'LineWidth',lw);
plot(ta(k), rad2deg(unwrap(a.S(k,3))),'Color',c2,'LineWidth',lw);
plot(F3.t, rad2deg(unwrap(F3.psi)),'Color',c1,'LineWidth',lw);
xlim([0 70]); xlabel('Time since commands enabled (s)'); ylabel('Yaw angle (deg)'); style(ax)
legend('Reference','Simulation','Flight','Location','northwest');
ax = axes('Position',[0.57 0.19 0.40 0.76]); hold on
plot(F2.t, U(:,4),'Color',c1,'LineWidth',lw);
plot(F2.t, U(:,3),'Color',c2,'LineWidth',lw);
xlim([0 70]); ylim([-0.15 0.15]); xlabel('Time since commands enabled (s)'); ylabel('Normalised command'); style(ax)
legend('Roll','Pitch','Location','northeast');
save_fig(fig,out,'fig4_yaw_commands');
ey = angle(exp(1i*(F3.psi - F3.psid)));
fprintf('yaw rms %.2f max %.2f deg | max roll %.3f pitch %.3f\n', rad2deg(sqrt(mean(ey.^2))), rad2deg(max(abs(ey))), max(abs(U(:,4))), max(abs(U(:,3))));

%% Fig 6 - line of sight: Delta and V sweeps (+ flight)
d05 = sim('los_D0.5'); d1 = sim('los_D1'); d2 = sim('los_D2'); v2 = sim('los_V0.2'); v5 = sim('los_V0.5');
xe = @(r) r.S(:,8) - (interp1(r.t,r.S(:,8),r.TEN) + 1);       % cross-track error (path at y0 + 1 m)
fe = F5.y - (F5.y(1) + 1);
fig = figure('Visible','off'); fig.UserData = 12;
ax = subplot(2,1,1); hold on
plot(rel(d05),xe(d05),'Color',c3,'LineWidth',lw); plot(rel(d1),xe(d1),'Color',c2,'LineWidth',lw); plot(rel(d2),xe(d2),'Color',c5,'LineWidth',lw);
plot(F5.t,fe,'Color',c1,'LineWidth',lw);
xlim([0 40]); ylabel('Cross-track error (m)'); style(ax)
legend('\Delta = 0.5 m','\Delta = 1 m (flown)','\Delta = 2 m','Flight (\Delta = 1 m)','Location','southeast');
ax = subplot(2,1,2); hold on
plot(rel(d1),xe(d1),'Color',c2,'LineWidth',lw); plot(rel(v2),xe(v2),'Color',c3,'LineWidth',lw); plot(rel(v5),xe(v5),'Color',c5,'LineWidth',lw);
plot(F5.t,fe,'Color',c1,'LineWidth',lw);
xlim([0 40]); xlabel('Time since commands enabled (s)'); ylabel('Cross-track error (m)'); style(ax)
legend('V = 0.1 m/s (flown)','V = 0.2 m/s','V = 0.5 m/s','Flight (V = 0.1 m/s)','Location','southeast');
save_fig(fig,out,'fig6_los');

%% Numbers for the captions / summary table
fid = fopen(fullfile(here,'rmse_table.tex'),'w');
fprintf(fid,'\\begin{tabular}{lcc}\n\\toprule\n');
fprintf(fid,'Experiment & Simulation & Flight \\\\\n\\midrule\n');
sn = {'circ_const','circ_ctr_nodist_exp3','circ_ctr_nodist_exp4'};
lb = {'Constant yaw','Yaw to centre, inertial','Yaw to centre, body'};
fs = {F2,F3,F4};
for i = 1:3
    a = sim(sn{i}); k = a.t - a.TEN > 20; e = errn(a);
    rs = 100*sqrt(mean(e(k).^2));
    e = ferr(fs{i}); rf = 100*sqrt(mean(e(fs{i}.t > 20).^2));
    fprintf(fid,'%s & %.1f & %.1f \\\\\n', lb{i}, rs, rf);
end
fprintf(fid,'\\bottomrule\n\\end{tabular}\n');
fclose(fid);
fprintf('--- metrics (RMS / max of position error, tracking phase) ---\n');
w = @(e,t,t0) [sqrt(mean(e(t>t0).^2)) max(e(t>t0))];
for nm = {'g_qp0.25','g_qp1','g_qp4','line_nodist_noadapt','line_nodist_adapt','circ_const','circ_ctr_nodist_exp3','circ_ctr_nodist_exp4','los_D0.5','los_D1','los_D2','los_V0.2','los_V0.5'}
    r = sim(nm{1}); m1 = w(errn(r),rel(r),0); m2 = w(errn(r),rel(r),20);
    fprintf('%-22s all: rms %.3f max %.3f | t>20s: rms %.3f max %.3f | max|tilt cmd| %.3f deg\n', nm{1}, m1, m2, ...
        max(max(abs(r.U(r.t>r.TEN,3:4))))*pitch_per_unit*180/pi);
end
for q = {{'F1',F1},{'F2',F2},{'F3',F3},{'F4',F4},{'F5',F5}}
    f = q{1}{2}; e = ferr(f);
    fprintf('%-4s flight: dur %.1f s  all: rms %.3f max %.3f | t>20s: rms %.3f max %.3f\n', q{1}{1}, f.t(end), w(e,f.t,0), w(e,f.t,20));
end

function style(ax), set(ax,'FontSize',10,'Box','on'); grid(ax,'on'); end
function save_fig(fig,out,name)
    set(findall(fig,'Type','line'),'LineWidth',0.75,'LineJoin','round');
    d = fig.UserData; if isscalar(d), d = [15 d]; end
    set(fig,'Units','centimeters','Position',[2 2 d]);
    exportgraphics(fig,[out '/' name '.pdf'],'ContentType','vector');
    exportgraphics(fig,[out '/' name '.png'],'Resolution',110);
    close(fig);
end

