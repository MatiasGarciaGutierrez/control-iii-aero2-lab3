% Part II: compare the course feedback-linearizing controller with PD + gravity.
nlc_setup
if verLessThan('matlab','24.2')
    releaseSuffix = '_R2021a';
else
    releaseSuffix = '_R2024b';
end
baseline = ['lin_feedback_simplified' releaseSuffix];
pdModel = ['pd_gravity' releaseSuffix];
pdFile = fullfile(fileparts(fileparts(mfilename('fullpath'))), ...
    'simulink',[pdModel '.slx']);

% Tune at the level configuration, then retain fixed gains over the profile.
wn = 5.83/3;
kpPD = [Jph Jth]*wn^2;
kdPD = 2*[Jph Jth]*wn;

if ~isfile(pdFile)
    load_system(baseline);
    save_system(baseline,pdFile);
    load_system(pdFile);
    controller = find(sfroot,'-isa','Stateflow.EMChart', ...
        'Path',[pdModel '/MATLAB Function']);
    controller.Script = strjoin({
        'function tau = fcn(theta, unusedDtheta, unusedDpsi, v1, v2)'
        '% Keep the existing input ports so the outer loops can be reused.'
        'L = 0.167; G = 0.0254; kF = 2.5526e-5; kT = 4.2487e-6;'
        'Gamma = [cos(theta),0;0,1]*[-kT,L*kF;L*kF,kT];'
        'tau = Gamma\([v1; v2] + [0; G*sin(theta)]);'
        'end'}, newline);
    outerLoops = {'Subsystem3','Subsystem2'}; % yaw, pitch
    for axisIndex = 1:2
        loop = [pdModel '/' outerLoops{axisIndex}];
        set_param([loop '/Gain'],'Gain',num2str(kpPD(axisIndex),17));
        set_param([loop '/Gain1'],'Gain',num2str(kdPD(axisIndex),17));
        set_param([loop '/Gain2'],'Gain','0');
    end
    set_param(pdModel,'StopTime','tmax');
    save_system(pdModel);
end
load_system(pdModel);

models = {baseline,pdModel,pdModel,pdModel,pdModel};
names = {'Feedback linearization';'PD + gravity';'PD with 4x Kd'; ...
    'PD with 16x Kd';'PD with 64x Kd'};
factor = [1 1 4 16 64];
rmsError = zeros(numel(models),2);
peakError = rmsError;
voltageLimited = zeros(numel(models),1);

figure;
layout = tiledlayout(2,1);
yawAxes = nexttile(layout);
pitchAxes = nexttile(layout);
hold(yawAxes,'on'); hold(pitchAxes,'on');
for n = 1:numel(models)
    input = Simulink.SimulationInput(models{n});
    input = input.setModelParameter('StopTime',num2str(tmax));
    if n > 2
        input = input.setBlockParameter([pdModel '/Subsystem3/Gain1'], ...
            'Gain',num2str(factor(n)*kdPD(1),17));
        input = input.setBlockParameter([pdModel '/Subsystem2/Gain1'], ...
            'Gain',num2str(factor(n)*kdPD(2),17));
    end
    result = sim(input);
    t = result.logtime;
    data = result.logdata;
    % Mux log: yaw ref, yaw, pitch ref, pitch, rotor speeds, motor voltages.
    e = data(:,[2 4])-data(:,[1 3]);
    rmsError(n,:) = sqrt(trapz(t,e.^2)/(t(end)-t(1)));
    peakError(n,:) = max(abs(e),[],1);
    voltageLimited(n) = 100*mean(any(abs(data(:,7:8))>=24-1e-9,2));
    if n <= 2
        plot(yawAxes,t,e(:,1),'DisplayName',names{n});
        plot(pitchAxes,t,e(:,2),'DisplayName',names{n});
    end
end
grid(yawAxes,'on'); grid(pitchAxes,'on');
ylabel(yawAxes,'Yaw error (rad)'); ylabel(pitchAxes,'Pitch error (rad)');
xlabel(pitchAxes,'Time (s)');
legend(yawAxes,'Location','best');
metrics = table(names,rmsError(:,1),rmsError(:,2),peakError(:,1), ...
    peakError(:,2),voltageLimited,'VariableNames',{'Controller','YawRMS', ...
    'PitchRMS','YawPeak','PitchPeak','VoltageLimitPct'});
disp(metrics);
