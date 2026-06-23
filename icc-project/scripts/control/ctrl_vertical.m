function [dampingCmd, ctrlState] = ctrl_vertical(suspState, ctrlState, CTRL, dt)
% Emergency semi-active skyhook CDC
if nargin < 2 || isempty(ctrlState), ctrlState = struct(); end
cMin = CTRL.VER.cMin; cMax = CTRL.VER.cMax;
cNom = 0.5*(cMin+cMax);

if nargin < 1 || isempty(suspState) || ~isfield(suspState,'zs_dot') || ~isfield(suspState,'zu_dot')
    dampingCmd = cNom*ones(4,1);
    return;
end

zsd = suspState.zs_dot(:);
zud = suspState.zu_dot(:);
if numel(zsd) ~= 4 || numel(zud) ~= 4
    dampingCmd = cNom*ones(4,1);
    return;
end

rel = zsd - zud;
dampingCmd = cMin*ones(4,1);
for i = 1:4
    if zsd(i)*rel(i) > 0
        dampingCmd(i) = cMax;
    else
        dampingCmd(i) = cMin;
    end
end
dampingCmd = min(max(dampingCmd, cMin), cMax);
end
