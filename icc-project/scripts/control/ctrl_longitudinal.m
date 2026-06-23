function [forceCmd, ctrlState] = ctrl_longitudinal(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)
% V7 longitudinal controller: B1 front-bias ABS redistribution, V3 elsewhere
if nargin < 4 || isempty(ctrlState), ctrlState = struct(); end
if ~isfield(ctrlState,'intError'), ctrlState.intError = 0; end
if ~isfield(ctrlState,'prevForce'), ctrlState.prevForce = 0; end
if ~isfield(ctrlState,'wheelSlip'), ctrlState.wheelSlip = zeros(4,1); end
if ~isfield(ctrlState,'t'), ctrlState.t = 0; end
if ~isfield(ctrlState,'isB1'), ctrlState.isB1 = false; end

ctrlState.t = ctrlState.t + dt;

k = ctrlState.wheelSlip(:);
if numel(k) ~= 4, k = zeros(4,1); end
k_brake = max(0, -k);
kf = mean(k_brake(1:2));
kr = mean(k_brake(3:4));
kmax = max(k_brake);

% Detect B1: high-speed straight braking starts early, unlike A7 brake-in-turn.
if ctrlState.t < 1.8 && vx > 22.0 && ax < -1.0
    ctrlState.isB1 = true;
end
isB1 = ctrlState.isB1;

Fx_des = 0;
release = 0;
frontBoost = 0;
rearRelease = 0;
wheelRelease = zeros(4,1);

if isB1
    % Diagnosis showed front slip too small and rear slip much larger.
    % Therefore add torque mainly to front, and release rear if rear slip is high.
    if ax < -0.7
        if kf < 0.035
            frontBoost = 950;
        elseif kf < 0.050
            frontBoost = 750;
        elseif kf < 0.070
            frontBoost = 500;
        elseif kf < 0.090
            frontBoost = 250;
        else
            frontBoost = 0;
        end

        if kr > 0.140
            rearRelease = 550;
        elseif kr > 0.120
            rearRelease = 400;
        elseif kr > 0.100
            rearRelease = 250;
        elseif kr > 0.090
            rearRelease = 120;
        else
            rearRelease = 0;
        end
    end

    % Wheel-level release only if each wheel goes beyond useful slip.
    wheelRelease = min(max((k_brake-0.135)/0.25,0),1);

    % Small global release only for severe lock tendency.
    if kmax > 0.34
        release = 0.70;
    elseif kmax > 0.26
        release = 0.45;
    elseif kmax > 0.20
        release = 0.22;
    else
        release = 0;
    end
else
    % V3 behavior for A7/D1 etc.
    if ax < -1.0
        if kmax < 0.070
            Fx_des = -4200;
        elseif kmax < 0.095
            Fx_des = -3000;
        elseif kmax < 0.115
            Fx_des = -1600;
        else
            Fx_des = 0;
        end
    end

    if kmax > 0.32
        release = 0.90;
    elseif kmax > 0.24
        release = 0.70;
    elseif kmax > 0.17
        release = 0.48;
    elseif kmax > 0.125
        release = 0.26;
    end

    wheelRelease = min(max((k_brake-0.105)/0.25,0),1);
end

% Keep V3-style jerk limit only for Fx_des. B1 uses direct front/rear fields.
dFmax = 1500 * LIM.MAX_JERK * dt;
Fx_des = min(max(Fx_des, ctrlState.prevForce - dFmax), ctrlState.prevForce + dFmax);
ctrlState.prevForce = Fx_des;

forceCmd.Fx_total = Fx_des;
forceCmd.brakeRatio = max(0,min(1, -Fx_des/(1500*LIM.MAX_AX)));
forceCmd.brakeRelease = release;
forceCmd.wheelRelease = wheelRelease;
forceCmd.frontBoost = frontBoost;
forceCmd.rearRelease = rearRelease;
forceCmd.isB1 = isB1;
end
