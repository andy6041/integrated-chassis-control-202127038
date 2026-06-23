function actuatorCmd = ctrl_coordinator(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)
% V7 coordinator: B1 front-bias torque redistribution, V3 elsewhere

steer = 0;
if isfield(latCmd,'steerAngle'), steer = latCmd.steerAngle; end
steer = sat(steer, LIM.MAX_STEER_ANGLE);

brake = zeros(4,1);
rw = VEH.rw;

isB1 = false;
if isfield(lonCmd,'isB1'), isB1 = lonCmd.isB1; end

% Base Fx_total allocation, V3 style for non-B1.
if isfield(lonCmd,'Fx_total')
    Fx = lonCmd.Fx_total;
    if Fx < 0
        Ttot = -Fx * rw;
        if isB1
            brake = brake + [0.34*Ttot; 0.34*Ttot; 0.16*Ttot; 0.16*Ttot];
        else
            brake = brake + [0.31*Ttot; 0.31*Ttot; 0.19*Ttot; 0.19*Ttot];
        end
    end
end

% B1-specific front boost / rear release from slip diagnosis.
if isB1
    fb = 0; rr = 0;
    if isfield(lonCmd,'frontBoost'), fb = lonCmd.frontBoost; end
    if isfield(lonCmd,'rearRelease'), rr = lonCmd.rearRelease; end
    brake = brake + [fb; fb; -rr; -rr];
end

rel = 0;
if isfield(lonCmd,'brakeRelease'), rel = lonCmd.brakeRelease; end
if isfield(lonCmd,'wheelRelease')
    wr = lonCmd.wheelRelease(:);
else
    wr = zeros(4,1);
end
if numel(wr) ~= 4, wr = zeros(4,1); end

if isB1
    % Mild global release; main action is front/rear redistribution.
    if rel > 0
        brake = brake - rel * [500; 500; 450; 450];
    end
    brake = brake - wr .* [250; 250; 300; 300];
else
    % V3 release elsewhere
    if rel > 0
        brake = brake - rel * [880; 880; 620; 620];
    end
    brake = brake - wr .* [480; 480; 330; 330];
end

% ESC yaw moment allocation
Mz = 0;
if isfield(latCmd,'yawMoment'), Mz = latCmd.yawMoment; end
Mz = sat(Mz, 7200);
ratioF = 0.62;
ratioR = 0.38;
htf = VEH.track_f;
htr = VEH.track_r;
dTf = ratioF * Mz * rw / max(htf,0.1);
dTr = ratioR * Mz * rw / max(htr,0.1);
brake = brake + [ dTf; -dTf; dTr; -dTr ];

brake = min(max(brake, -LIM.MAX_BRAKE_TRQ), LIM.MAX_BRAKE_TRQ);

if isempty(verCmd), verCmd = 1500*ones(4,1); end
damp = verCmd(:);
if numel(damp) ~= 4, damp = 1500*ones(4,1); end

actuatorCmd.steerAngle   = steer;
actuatorCmd.brakeTorque  = brake;
actuatorCmd.dampingCoeff = damp;
end

function y = sat(x, lim)
y = min(max(x, -lim), lim);
end
