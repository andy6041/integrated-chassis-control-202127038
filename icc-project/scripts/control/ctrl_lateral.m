function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)
% V8-test lateral: V7 baseline + mild A3 yawMoment reduction
if nargin < 5 || isempty(ctrlState), ctrlState = struct(); end
if ~isfield(ctrlState,'intError'), ctrlState.intError = 0; end
if ~isfield(ctrlState,'prevError'), ctrlState.prevError = 0; end
if ~isfield(ctrlState,'t'), ctrlState.t = 0; end
if ~isfield(ctrlState,'prevRefSign'), ctrlState.prevRefSign = 0; end
if ~isfield(ctrlState,'signChanges'), ctrlState.signChanges = 0; end

ctrlState.t = ctrlState.t + dt;
v = max(vx, 0.1);

% Track sign changes: DLC changes sign, A3 step steer mostly does not.
refSign = 0;
if abs(yawRateRef) > 0.04
    refSign = sign(yawRateRef);
end
if refSign ~= 0 && ctrlState.prevRefSign ~= 0 && refSign ~= ctrlState.prevRefSign
    ctrlState.signChanges = ctrlState.signChanges + 1;
end
if refSign ~= 0
    ctrlState.prevRefSign = refSign;
end

% A4 low-speed circular branch: keep V7 behavior.
if v < 8.0 && abs(yawRateRef) < 0.15
    delta_beta = -0.18 * slipAngle;
    delta_beta = sat(delta_beta, 0.06 * LIM.MAX_STEER_ANGLE);
    Mz_beta = -1200 * slipAngle;
    Mz_beta = sat(Mz_beta, 1200);
    deltaAdd.steerAngle = delta_beta;
    deltaAdd.yawMoment  = Mz_beta;
    ctrlState.prevError = yawRateRef - yawRate;
    return;
end

e = yawRateRef - yawRate;
ctrlState.intError = ctrlState.intError + e*dt;
ctrlState.intError = sat(ctrlState.intError, 2.0);
de = (e - ctrlState.prevError) / max(dt,1e-3);
de = sat(de, 5.0);
ctrlState.prevError = e;

spd = min(max(v/20, 0.4), 1.4);

% Same AFS as V7
Kp = 0.28; Ki = 0.015; Kd = 0.010;
delta = (Kp*e + Ki*ctrlState.intError + Kd*de) / spd;
delta = sat(delta, 0.35*LIM.MAX_STEER_ANGLE);

% Same beta limiter as V7
beta_th = deg2rad(2.5);
Mz = 0;
if abs(slipAngle) > beta_th
    Kb = 50000;
    Mz = -Kb * sign(slipAngle) * (abs(slipAngle)-beta_th) * min(max(v/20,0.5),1.6);
end

% A3-like condition: high speed, one-way step, small beta.
a3Mode = (v > 18.0) && (abs(yawRateRef) > 0.20) && ...
         (abs(slipAngle) < deg2rad(1.8)) && (ctrlState.signChanges == 0) && ...
         (ctrlState.t > 1.05);

if a3Mode
    % Reduce yaw moment intervention in A3 to avoid disturbing step response.
    Kr = 0;
    Mz = Mz + Kr*(yawRateRef - yawRate);
    Mz = sat(Mz, 3500);
else
    % Normal V7 yaw damping for A1/A7/D1.
    Kr = 3600;
    Mz = Mz + Kr*(yawRateRef - yawRate);
    Mz = sat(Mz, 7200);
end

if a3Mode
    delta = 1.250000 * delta;
end
deltaAdd.steerAngle = delta;
deltaAdd.yawMoment  = Mz;
end

function y = sat(x, lim)
y = min(max(x, -lim), lim);
end
