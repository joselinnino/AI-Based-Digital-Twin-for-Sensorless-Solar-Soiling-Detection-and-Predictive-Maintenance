%% build_PV_DT_Simulink.m
% Builds, saves, runs and plots a Simulink model of the AI-enhanced Digital
% Twin for sensorless PV soiling estimation, counterfactual energy loss and
% cleaning recommendation.
%
% Contains an explicit PV PANEL subsystem (PV_Panel): a 5 kW array
% (6 series modules x 60 cells) modelled from its datasheet behaviour:
%   Isc = Isc_stc * G_eff/1000 * (1 + alpha*(T-25))
%   Voc = Voc_stc + n*Ns*Vt*ln(G_eff/1000) + beta*(T-25)
%   Vmp = 0.82*Voc,  Pmp = FF*Voc*Isc  (FF = 0.76)
%   G_eff = G * (1 - soiling)           (soiling attenuates light on cells)
% Outputs: DC voltage, DC current, DC power.
%
% Requirements: MATLAB R2016b or newer + Simulink only. No toolboxes.
% Usage:        run this file (F5). It creates PV_DigitalTwin_Soiling.slx
%
% Time convention: 1 simulation second = 1 hour. Stop time 240 = 10 days.
% Energy: integrating W over "hours" gives Wh directly.

clear; clc;
mdl = 'PV_DigitalTwin_Soiling';

if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
open_system(mdl);

%% ---------------- Solver settings (fixed step, no toolbox needed) -------
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode3', ...
    'FixedStep', '0.05', 'StopTime', '240');

%% ---------------- 1. Environment (irradiance, temperature) --------------
addb(mdl,'Sine Wave','G_sine',   0,0, 'Amplitude','1000','Frequency','2*pi/24','Phase','-pi/2');
addb(mdl,'Saturation','G_sat',   1,0, 'UpperLimit','1200','LowerLimit','0');
addb(mdl,'Random Number','G_noise',0,1,'Mean','0','Variance','25','Seed','1','SampleTime','0.05');
addb(mdl,'Sum','G_sum',          1,1, 'Inputs','++');
addb(mdl,'Saturation','G_meas',  2,1, 'UpperLimit','1200','LowerLimit','0');

addb(mdl,'Constant','Tamb_const',0,2, 'Value','25');
addb(mdl,'Sine Wave','Tamb_sine', 0,3, 'Amplitude','8','Frequency','2*pi/24','Phase','-2*pi*9/24');
addb(mdl,'Sum','Tamb_sum',        1,2, 'Inputs','++');
addb(mdl,'Gain','Tmod_gain',      1,3, 'Gain','0.03125');   % (NOCT-20)/800
addb(mdl,'Sum','Tmod_sum',        2,2, 'Inputs','++');

addb(mdl,'Constant','One',        4,3, 'Value','1');

%% ---------------- 2. True soiling (synthetic sawtooth) --------------------
% 0 -> 20 % over 120 h, then reset (cleaning event). Clock + mod + gain.
addb(mdl,'Clock','Soil_clock',      0,4);
addb(mdl,'Constant','Soil_period',  0,6, 'Value','120');
addb(mdl,'Math Function','Soil_mod',1,4, 'Operator','mod');
addb(mdl,'Gain','Soil_true',        1,5, 'Gain','0.2/120');

%% ---------------- 3. PV PANEL (physical plant) and DIGITAL TWIN -----------
buildPanel(mdl);
buildTwin(mdl);

%% ---------------- 4. Sensorless soiling estimation ------------------------
addb(mdl,'MinMax','Den_max',      5,6, 'Function','max','Inputs','2');
addb(mdl,'Product','Ratio',       6,6, 'Inputs','*/');
addb(mdl,'Sum','S_inst',          7,6, 'Inputs','+-');
addb(mdl,'Switch','Gate',         8,6, 'Criteria','u2 >= Threshold','Threshold','300');
addb(mdl,'Memory','Hold',         8,7);
addb(mdl,'Transfer Fcn','S_lag',  9,6, 'Numerator','[1]','Denominator','[6 1]');

%% ---------------- 5. Severity, energy loss, cleaning advice --------------
addb(mdl,'Gain','Sev_gain',      10,5, 'Gain','20');
addb(mdl,'Rounding Function','Sev_floor',11,5,'Operator','floor');
addb(mdl,'Saturation','Sev_sat', 12,5, 'UpperLimit','3','LowerLimit','0');
addb(mdl,'Relay','Clean_relay',  10,7, 'OnSwitchValue','0.10','OffSwitchValue','0.04', ...
    'OnOutputValue','1','OffOutputValue','0');
addb(mdl,'Sum','Loss_sum',        5,8, 'Inputs','+-');
addb(mdl,'Integrator','Loss_int', 6,8);
addb(mdl,'Gain','E_rec',          7,8, 'Gain','0.001');      % Wh -> kWh

%% ---------------- 6. Scopes and logging ----------------------------------
addb(mdl,'Scope','Scope_Env',     6,0);
set_param([mdl '/Scope_Env'],'NumInputPorts','2');
addb(mdl,'Scope','Scope_Panel',   7,3);
set_param([mdl '/Scope_Panel'],'NumInputPorts','2');
addb(mdl,'Scope','Scope_Power',   7,2);
set_param([mdl '/Scope_Power'],'NumInputPorts','2');
addb(mdl,'Scope','Scope_Soiling',11,6);
set_param([mdl '/Scope_Soiling'],'NumInputPorts','2');
addb(mdl,'Scope','Scope_Maint',  13,7);
set_param([mdl '/Scope_Maint'],'NumInputPorts','3');

names = {'S_est','S_true','E_rec_kWh','P_act_W','P_clean_W','Severity','V_dc_V','I_dc_A'};
for k = 1:numel(names)
    addb(mdl,'To Workspace',['TW_' names{k}],12+mod(k,2),9+floor(k/2), ...
        'VariableName',names{k},'SaveFormat','Timeseries');
end

%% ---------------- Wiring --------------------------------------------------
L = @(a,b) add_line(mdl,a,b,'autorouting','on');

% irradiance
L('G_sine/1','G_sat/1');
L('G_sat/1','G_sum/1');   L('G_noise/1','G_sum/2');
L('G_sum/1','G_meas/1');
% temperature
L('Tamb_const/1','Tamb_sum/1'); L('Tamb_sine/1','Tamb_sum/2');
L('G_sat/1','Tmod_gain/1');
L('Tamb_sum/1','Tmod_sum/1');   L('Tmod_gain/1','Tmod_sum/2');
% true soiling sawtooth
L('Soil_clock/1','Soil_mod/1');  L('Soil_period/1','Soil_mod/2');
L('Soil_mod/1','Soil_true/1');
% PV panel: inputs (G, Tmod, soiling) -> outputs (V, I, P)
L('G_sat/1','PV_Panel/1');  L('Tmod_sum/1','PV_Panel/2');  L('Soil_true/1','PV_Panel/3');
% digital twin: inputs (measured G, Tmod) -> clean-state power
L('G_meas/1','Digital_Twin/1');  L('Tmod_sum/1','Digital_Twin/2');
% soiling estimation
L('Digital_Twin/1','Den_max/1'); L('One/1','Den_max/2');
L('PV_Panel/3','Ratio/1');       L('Den_max/1','Ratio/2');
L('One/1','S_inst/1');           L('Ratio/1','S_inst/2');
L('S_inst/1','Gate/1');          L('Digital_Twin/1','Gate/2');
L('Hold/1','Gate/3');
L('Gate/1','Hold/1');
L('Gate/1','S_lag/1');
% severity and relay
L('S_lag/1','Sev_gain/1');      L('Sev_gain/1','Sev_floor/1');
L('Sev_floor/1','Sev_sat/1');
L('S_lag/1','Clean_relay/1');
% counterfactual energy loss
L('Digital_Twin/1','Loss_sum/1'); L('PV_Panel/3','Loss_sum/2');
L('Loss_sum/1','Loss_int/1');     L('Loss_int/1','E_rec/1');
% scopes
L('G_sat/1','Scope_Env/1');     L('Tmod_sum/1','Scope_Env/2');
L('PV_Panel/1','Scope_Panel/1'); L('PV_Panel/2','Scope_Panel/2');
L('PV_Panel/3','Scope_Power/1'); L('Digital_Twin/1','Scope_Power/2');
L('Soil_true/1','Scope_Soiling/1'); L('S_lag/1','Scope_Soiling/2');
L('Sev_sat/1','Scope_Maint/1'); L('Clean_relay/1','Scope_Maint/2');
L('E_rec/1','Scope_Maint/3');
% logging
L('S_lag/1','TW_S_est/1');        L('Soil_true/1','TW_S_true/1');
L('E_rec/1','TW_E_rec_kWh/1');    L('PV_Panel/3','TW_P_act_W/1');
L('Digital_Twin/1','TW_P_clean_W/1'); L('Sev_sat/1','TW_Severity/1');
L('PV_Panel/1','TW_V_dc_V/1');    L('PV_Panel/2','TW_I_dc_A/1');

% Title note on the canvas (add_annotation does not exist; use the class).
try
    Simulink.Annotation(mdl, ['AI-enhanced Digital Twin: sensorless PV soiling ' ...
        'estimation, counterfactual energy loss, cleaning recommendation ' ...
        '(1 s = 1 h)']);
catch
    % cosmetic only - never block the build
end

% Compile-check the diagram before simulating so any wiring problem is
% reported immediately with the offending block.
set_param(mdl, 'SimulationCommand', 'update');

%% ---------------- Save, simulate, analyse ---------------------------------
save_system(mdl, [mdl '.slx']);
simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');

S_est  = simOut.get('S_est');      S_true = simOut.get('S_true');
E_kWh  = simOut.get('E_rec_kWh');  Pact   = simOut.get('P_act_W');
Pcln   = simOut.get('P_clean_W');  Sev    = simOut.get('Severity');
Vdc    = simOut.get('V_dc_V');     Idc    = simOut.get('I_dc_A');

t   = S_est.Time(:);
idx = t > 48;                       % skip start-up transient
mae = mean(abs(S_est.Data(idx) - S_true.Data(idx))) * 100;
fprintf('Soiling estimation MAE (t > 48 h): %.2f %%\n', mae);
fprintf('Peak PV power                     : %.0f W\n', max(Pact.Data));
fprintf('Recoverable energy over 10 days   : %.1f kWh\n', E_kWh.Data(end));

figure('Name','PV Digital Twin results','Color','w');
subplot(3,1,1);
plot(Pact.Time, Pact.Data, Pcln.Time, Pcln.Data, '--'); grid on;
ylabel('Power (W)'); legend('PV panel (soiled)','Twin clean baseline'); title('Power');
subplot(3,1,2);
plot(S_true.Time, S_true.Data*100, S_est.Time, S_est.Data*100); grid on;
ylabel('Soiling (%)'); legend('True (synthetic)','Estimated'); title('Soiling');
subplot(3,1,3);
yyaxis left;  plot(E_kWh.Time, E_kWh.Data); ylabel('Recoverable energy (kWh)');
yyaxis right; stairs(Sev.Time, Sev.Data); ylabel('Severity 0-3');
xlabel('Time (h)'); grid on; title('Counterfactual loss and severity');

figure('Name','PV panel electrical output','Color','w');
subplot(2,1,1); plot(Vdc.Time, Vdc.Data); grid on;
ylabel('DC voltage (V)'); title('PV panel terminal voltage');
subplot(2,1,2); plot(Idc.Time, Idc.Data); grid on;
ylabel('DC current (A)'); xlabel('Time (h)'); title('PV panel terminal current');

open_system([mdl '/Scope_Soiling']);

%% ---------------- Subsystem builders --------------------------------------
function buildPanel(mdl)
    sub = [mdl '/PV_Panel'];
    add_block('built-in/SubSystem', sub, 'Position', [420 440 540 540]);
    addb(sub,'Inport','In_G',   0,0);
    addb(sub,'Inport','In_T',   0,1);
    addb(sub,'Inport','In_Soil',0,2);
    addb(sub,'Constant','One',  0,3, 'Value','1');
    addb(sub,'Sum','Trans',     1,2, 'Inputs','+-');             % 1 - soiling
    addb(sub,'Product','G_eff', 2,1);                            % light on cells
    addb(sub,'Saturation','G_log',3,0,'UpperLimit','1200','LowerLimit','1');
    addb(sub,'Mux','Mux3',      4,1, 'Inputs','3');
    addb(sub,'Fcn','Voc',       5,0, 'Expr','370 + 11.1*log(u[1]/1000) - 1.11*(u[3]-25)');
    addb(sub,'Fcn','Isc',       5,2, 'Expr','17.8*(u[2]/1000)*(1+0.0005*(u[3]-25))');
    addb(sub,'Gain','V_gain',   6,0, 'Gain','0.82');             % Vmp = 0.82 Voc
    addb(sub,'Gain','I_gain',   6,2, 'Gain','0.927');            % Imp = 0.927 Isc
    addb(sub,'Product','P_prod',7,1);                            % FF = 0.76
    addb(sub,'Outport','Out_V', 8,0);
    addb(sub,'Outport','Out_I', 8,2);
    addb(sub,'Outport','Out_P', 8,1);
    Ls = @(a,b) add_line(sub,a,b,'autorouting','on');
    Ls('One/1','Trans/1');      Ls('In_Soil/1','Trans/2');
    Ls('In_G/1','G_eff/1');     Ls('Trans/1','G_eff/2');
    Ls('G_eff/1','G_log/1');
    Ls('G_log/1','Mux3/1');     Ls('G_eff/1','Mux3/2');   Ls('In_T/1','Mux3/3');
    Ls('Mux3/1','Voc/1');       Ls('Mux3/1','Isc/1');
    Ls('Voc/1','V_gain/1');     Ls('Isc/1','I_gain/1');
    Ls('V_gain/1','P_prod/1');  Ls('I_gain/1','P_prod/2');
    Ls('V_gain/1','Out_V/1');   Ls('I_gain/1','Out_I/1'); Ls('P_prod/1','Out_P/1');
end

function buildTwin(mdl)
    % Learned clean-state baseline: same physics family, fitted parameters
    % (1 % low gain = model mismatch), driven by the NOISY measured irradiance.
    sub = [mdl '/Digital_Twin'];
    add_block('built-in/SubSystem', sub, 'Position', [420 560 540 640]);
    addb(sub,'Inport','In_G',   0,0);
    addb(sub,'Inport','In_T',   0,1);
    addb(sub,'Saturation','G_log',1,0,'UpperLimit','1200','LowerLimit','1');
    addb(sub,'Mux','Mux3',      2,1, 'Inputs','3');
    addb(sub,'Fcn','P_clean',   3,1, 'Expr', ...
        ['0.99*0.76014*(370 + 11.1*log(u[1]/1000) - 1.11*(u[3]-25))' ...
         '*17.8*(u[2]/1000)*(1+0.0005*(u[3]-25))']);
    addb(sub,'Outport','Out_P', 4,1);
    Ls = @(a,b) add_line(sub,a,b,'autorouting','on');
    Ls('In_G/1','G_log/1');
    Ls('G_log/1','Mux3/1');  Ls('In_G/1','Mux3/2');  Ls('In_T/1','Mux3/3');
    Ls('Mux3/1','P_clean/1'); Ls('P_clean/1','Out_P/1');
end

%% ---------------- Local helper -------------------------------------------
function addb(mdl, type, name, col, row, varargin)
    lib = containers.Map( ...
        {'Sine Wave','Constant','Clock','Math Function','Random Number', ...
         'Saturation','Relay','Sum','Gain','Product','MinMax', ...
         'Rounding Function','Switch','Memory','Transfer Fcn','Integrator', ...
         'Scope','To Workspace','Inport','Outport','Mux','Fcn'}, ...
        {'simulink/Sources/Sine Wave','simulink/Sources/Constant', ...
         'simulink/Sources/Clock','simulink/Math Operations/Math Function', ...
         'simulink/Sources/Random Number', ...
         'simulink/Discontinuities/Saturation','simulink/Discontinuities/Relay', ...
         'simulink/Math Operations/Sum','simulink/Math Operations/Gain', ...
         'simulink/Math Operations/Product','simulink/Math Operations/MinMax', ...
         'simulink/Math Operations/Rounding Function','simulink/Signal Routing/Switch', ...
         'simulink/Discrete/Memory','simulink/Continuous/Transfer Fcn', ...
         'simulink/Continuous/Integrator','simulink/Sinks/Scope', ...
         'simulink/Sinks/To Workspace','simulink/Sources/In1','simulink/Sinks/Out1', ...
         'simulink/Signal Routing/Mux','simulink/User-Defined Functions/Fcn'});
    x = 40 + col*130;  y = 40 + row*80;
    add_block(lib(type), [mdl '/' name], 'Position', [x y x+70 y+40]);
    for k = 1:2:numel(varargin)
        set_param([mdl '/' name], varargin{k}, varargin{k+1});
    end
end