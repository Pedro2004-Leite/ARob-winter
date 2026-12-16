% RUN_ALL_SIMS  Batch of Lab 3 simulations used for the draft figures.
% Runs on a private copy of the devkit (the repo is not touched). The flown weights
% are the defaults of tt_config.m; only the listed overrides change per run.
% No disturbance is injected anywhere. Writes sims.mat next to this file.
here = fileparts(mfilename('fullpath'));
repo_dk = fullfile(here,'..','DevKit_Lab3','ARDroneSimulinkDevKit_V1.1');
dk = [tempname '_devkit'];  copyfile(repo_dk, dk);
cd(fullfile(dk,'simulation')); addpath(fullfile(dk,'lib'), fullfile(dk,'functions'));

TEN = 15;   % [s] tracking enabled (take off at t = 0, as in the flights)

% ---- setup (setupTTSim without clear all / model load) ----
FMS.Ts = 0.03; timeDelay = FMS.Ts*4; setupARModel; simDT = 0.005;

m = 'ARDroneTTSim';
load_system(m);
% commands enabled: replace the constant by a step at TEN
blk = [m '/commands enabled']; pos = get_param(blk,'Position');
sw  = [m '/Manual Switch2']; ph = get_param(sw,'PortHandles');
delete_line(get_param(ph.Inport(2),'Line'));
delete_block(blk);
add_block('simulink/Sources/Step',[m '/enable step'],'Position',pos, ...
    'Time',num2str(TEN),'Before','0','After','1','SampleTime','0.03');
sp = get_param([m '/enable step'],'PortHandles');
add_line(m, sp.Outport(1), ph.Inport(2));
set_param(sw,'sw','0');                       % lower input = enabled signal
assert(strcmp(get_param([m '/Manual Switch1'],'sw'),'0'));   % take off
% logging
blks = find_system(m,'SearchDepth',1,'Type','block'); nm = get_param(blks,'Name');
pe = blks{startsWith(nm,'Position estimation')};
tr = blks{strcmp(nm,'MATLAB Function1')};
oc = blks{strcmp(nm,'Outer-loop Controller')};
setlog(pe,1,'est'); setlog(tr,1,'des'); setlog(tr,2,'dpd'); setlog(tr,4,'psid');
for k=1:4, setlog(oc,k,sprintf('u%d',k)); end
setlog([oc '/Discrete-Time Integrator'],1,'xi');
set_param(m,'SignalLogging','on','SignalLoggingName','logsout','SaveOutput','off', ...
    'ReturnWorkspaceOutputs','on','SimulationMode','normal');

% ---- run list ----
L = {};
L(end+1,:) = {'g_qp0.25',1,{},50};
L(end+1,:) = {'g_qp1',   1,{'ctrl.q_p',1},50};
L(end+1,:) = {'g_qp4',   1,{'ctrl.q_p',4},50};
L(end+1,:) = {'circ_const',2,{},82};
L(end+1,:) = {'line_nodist_noadapt',1,{'ctrl.adapt',0},50};
L(end+1,:) = {'line_nodist_adapt',  1,{},50};
L(end+1,:) = {'circ_ctr_nodist_exp3',3,{},82};
L(end+1,:) = {'circ_ctr_nodist_exp4',4,{},82};
L(end+1,:) = {'los_D0.5',5,{'traj.los_Delta',0.5},60};
L(end+1,:) = {'los_D1',  5,{},60};
L(end+1,:) = {'los_D2',  5,{'traj.los_Delta',2},60};
L(end+1,:) = {'los_V0.2',5,{'traj.los_V',0.2},60};
L(end+1,:) = {'los_V0.5',5,{'traj.los_V',0.5},60};

cfgf = [dk '/functions/tt_config.m'];
if ~isfile([cfgf '.orig']), copyfile(cfgf,[cfgf '.orig']); end
res = struct([]);
for r = 1:size(L,1)
    tic; ov = L{r,3};
    txt = fileread([cfgf '.orig']); extra = '';
    for i=1:2:numel(ov), extra = [extra sprintf('%s = %s;\n',ov{i},mat2str(ov{i+1}))]; end %#ok<AGROW>
    txt = strrep(txt,'cfg.experiment = EXPERIMENT;',[extra 'cfg.experiment = EXPERIMENT;']);
    fid = fopen(cfgf,'w'); fwrite(fid,txt); fclose(fid);
    rehash; clear functions %#ok<CLFUNC>
    set_param([m '/Experiment'],'Value',num2str(L{r,2}));
    set_param(m,'StopTime',num2str(L{r,4}));
    out = sim(m); ls = out.logsout; g = @(n) ls.get(n).Values;
    est = g('est'); fn = fieldnames(est); t = est.(fn{1}).Time; S = zeros(numel(t),9);
    for j=1:9, S(:,j) = squeeze(est.(fn{j}).Data); end
    rs = @(ts) interp1(ts.Time, orient(squeeze(ts.Data), numel(ts.Time)), t, 'previous','extrap');
    x.name = L{r,1}; x.exper = L{r,2}; x.ov = ov; x.t = t; x.TEN = TEN;
    x.S = S;                 % phi theta psi u v hdot x y h
    x.D = rs(g('des')); x.dpd = rs(g('dpd')); x.psid = rs(g('psid'));
    x.U = [rs(g('u1')) rs(g('u2')) rs(g('u3')) rs(g('u4'))];   % w_r dpsi_r theta_r phi_r
    x.xi = rs(g('xi'));
    if isempty(res), res = x; else, res(end+1) = x; end %#ok<SAGROW>
    fprintf('run %s done in %.0f s  (max |pos err| after enable %.3f m)\n', x.name, toc, ...
        max(hypot(S(t>TEN,7)-x.D(t>TEN,1), S(t>TEN,8)-x.D(t>TEN,2))));
end
copyfile([cfgf '.orig'], cfgf);
save(fullfile(here,'sims.mat'),'res');
close_system(m,0);

function setlog(blk,port,name)
ph = get_param(blk,'PortHandles');
set_param(ph.Outport(port),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name);
end

function A = orient(A,n)
if size(A,1)~=n, A = A.'; end
end
