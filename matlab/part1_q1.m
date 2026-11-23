% Build the Part I Q1 plant and run the open- and closed-loop experiments.
J = 0.01; KT = 0.2; Ke = 0.2;
Ra = 2; La = 0.05; d1 = 0.01; d2 = 0.005;
model = 'part1_q1_motor';
modelFile = fullfile(fileparts(fileparts(mfilename('fullpath'))), ...
    'simulink',[model '.slx']);
if ~bdIsLoaded(model)
    if isfile(modelFile)
        load_system(modelFile);
    else
        new_system(model);
        add_block('simulink/Sources/Sine Wave', [model '/Voltage'], ...
            'Amplitude', 'A', 'Frequency', 'omega', 'Position', [30 38 65 68]);
        add_block('simulink/User-Defined Functions/MATLAB Function', ...
            [model '/Motor dynamics'], 'Position', [145 34 295 100]);
        chart = find(sfroot, '-isa', 'Stateflow.EMChart', ...
            'Path', [model '/Motor dynamics']);
        chart.VectorOutputs1D = true;
        chart.Script = strjoin({
            'function dx = motor(x,u,J,KT,Ke,Ra,La,d1,d2)'
            'dx = [x(2);'
            '    (KT*x(3)-d1*x(2)-d2*x(2)*abs(x(2)))/J;'
            '    (-Ra*x(3)-Ke*x(2)+u)/La];'
            'end'}, newline);
        parameters = {'J','KT','Ke','Ra','La','d1','d2'};
        for n = 1:numel(parameters)
            parameter = chart.find('-isa','Stateflow.Data','Name',parameters{n});
            parameter.Scope = 'Parameter';
        end
        add_block('simulink/Continuous/Integrator', [model '/State'], ...
            'InitialCondition', 'x0', 'Position', [355 49 390 84]);
        add_block('simulink/Signal Routing/Demux', [model '/Components'], ...
            'Outputs','3','Position',[465 112 470 177]);
        add_block('simulink/Math Operations/Gain', [model '/Feedback'], ...
            'Gain','-k','Position',[145 146 190 176], 'Orientation','left');
        add_block('simulink/Math Operations/Sum', [model '/Input voltage'], ...
            'Inputs','++','Position',[95 45 115 75]);
        add_block('simulink/Sinks/To Workspace',[model '/Log state'], ...
            'VariableName','state','SaveFormat','Timeseries', ...
            'Position',[470 50 555 80]);
        add_block('simulink/Sinks/To Workspace',[model '/Log voltage'], ...
            'VariableName','voltage','SaveFormat','Timeseries', ...
            'Position',[147 205 240 235]);
        add_line(model,'Voltage/1','Input voltage/1','autorouting','on');
        add_line(model,'Feedback/1','Input voltage/2','autorouting','on');
        add_line(model,'Input voltage/1','Motor dynamics/2','autorouting','on');
        add_line(model,'Input voltage/1','Log voltage/1','autorouting','on');
        add_line(model,'Motor dynamics/1','State/1','autorouting','on');
        add_line(model,'State/1','Motor dynamics/1','autorouting','on');
        add_line(model,'State/1','Components/1','autorouting','on');
        add_line(model,'State/1','Log state/1','autorouting','on');
        add_line(model,'Components/3','Feedback/1','autorouting','on');
        save_system(model,modelFile);
    end
end

x0 = zeros(3,1);
A = 0.1;
k = 0;
frequencies = [0.5 1 3 5 8 10 10.62 12 15 20 40 80]';
gain = zeros(size(frequencies));
simulation = Simulink.SimulationInput(model);
for n = 1:numel(frequencies)
    omega = frequencies(n);
    period = 2*pi/omega;
    result = sim(simulation.setModelParameter('StopTime', num2str(40*period), ...
        'MaxStep',num2str(min(0.01,period/100)), 'RelTol','1e-7','AbsTol','1e-9'));
    t = result.state.Time;
    x = result.state.Data;
    u = result.voltage.Data;
    gain(n) = sqrt(trapz(t,x(:,3).^2)/trapz(t,u.^2));
end
disp(table(frequencies,gain));
figure;
plot(frequencies,gain,'o-'); hold on; yline(1/Ra,'--');
xlabel('Frequency (rad/s)'); ylabel('L2 gain (A/V)');
legend('Simulated ratio','Passivity bound','Location','best'); grid on;

x0 = [0;20;0];
A = 0;
k = 2; % V/A
result = sim(simulation.setModelParameter('StopTime','20', ...
    'MaxStep','0.01','RelTol','1e-7','AbsTol','1e-9'));
x = result.state.Data;
fprintf('Final state: [%.8f, %.3g, %.3g]\n', x(end,:));
figure;
tiledlayout(3,1);
labels = {'x_1 (rad)','x_2 (rad/s)','x_3 (A)'};
for n = 1:3
    nexttile;
    plot(result.state.Time,x(:,n)); ylabel(labels{n}); grid on;
end
xlabel('Time (s)');
