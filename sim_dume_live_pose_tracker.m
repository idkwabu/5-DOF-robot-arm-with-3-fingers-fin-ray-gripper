function [state, position, velocity, acceleration] = sim_dume_live_pose_tracker( ...
        state, target, timestamp, simTime, sampleTime, currentPosition, ...
        currentVelocity, currentAcceleration)
%SIM_DUME_LIVE_POSE_TRACKER Smoothly follow only the latest bridge target.
% Each accepted target gets a short five-sample quintic. Newer targets replace
% the current target immediately and replan from current kinematics; no queue
% or cadence-based smoothing is used.

target = target(:);
if isempty(target) || any(~isfinite(target))
    error('sim_dume:InvalidLiveTarget', 'Live pose target must be finite and nonempty.');
end
if ~isscalar(sampleTime) || ~isfinite(sampleTime) || sampleTime <= 0
    error('sim_dume:InvalidLiveTiming', 'Live tracker sample time must be positive and finite.');
end
if ~isscalar(timestamp) || (~isfinite(timestamp) && ~isnan(timestamp))
    timestamp = NaN;
end

if isempty(state)
    state = initialState(target, timestamp, simTime, 0);
    position = target;
    velocity = zeros(size(target));
    acceleration = zeros(size(target));
    return
end
if numel(state.TargetPose) ~= numel(target)
    error('sim_dume:LiveTargetSize', 'Live target size does not match tracker state.');
end
if nargin < 6 || isempty(currentPosition)
    [currentPosition, currentVelocity, currentAcceleration] = evaluate(state, simTime);
end
if nargin < 7 || isempty(currentVelocity)
    currentVelocity = zeros(size(target));
end
if nargin < 8 || isempty(currentAcceleration)
    currentAcceleration = zeros(size(target));
end
currentPosition = currentPosition(:);
currentVelocity = currentVelocity(:);
currentAcceleration = currentAcceleration(:);

if isfinite(timestamp) && isfinite(state.LastBridgeTimestamp) && ...
        timestamp <= state.LastBridgeTimestamp
    [position, velocity, acceleration] = evaluate(state, simTime);
    return
end

changed = any(abs(target - state.TargetPose) > 1e-10);
lastUpdatePeriod = state.LastUpdatePeriod;
if isfinite(timestamp)
    if isfinite(state.LastBridgeTimestamp)
        interval = timestamp - state.LastBridgeTimestamp;
        if interval > 0
            lastUpdatePeriod = interval;
        end
    end
    state.LastBridgeTimestamp = timestamp;
end
state.IsLivePose = 1;
if changed
    state = makeTrajectory(target, currentPosition, currentVelocity, ...
        currentAcceleration, state.LastBridgeTimestamp, simTime, 5*sampleTime);
    state.LastUpdatePeriod = lastUpdatePeriod;
else
    state.LastUpdatePeriod = lastUpdatePeriod;
end
state.IsLivePose = 1;
[position, velocity, acceleration] = evaluate(state, simTime);
end

function state = initialState(target, timestamp, simTime, sampleTime)
n = numel(target);
state = makeTrajectory(target, target, zeros(n,1), zeros(n,1), ...
    timestamp, simTime, sampleTime);
state.Duration = 0;
end

function state = makeTrajectory(target, startPose, startVelocity, ...
        startAcceleration, timestamp, simTime, duration)
n = numel(target);
state = struct('TargetPose', target(:), 'StartPose', startPose(:), ...
    'StartVelocity', startVelocity(:), 'StartAcceleration', startAcceleration(:), ...
    'StartTime', simTime, 'Duration', duration, 'IsLivePose', 1, ...
    'LastBridgeTimestamp', timestamp, 'LastUpdatePeriod', duration, ...
    'C0', zeros(n,1), 'C1', zeros(n,1), 'C2', zeros(n,1), ...
    'C3', zeros(n,1), 'C4', zeros(n,1), 'C5', zeros(n,1));
state = coefficients(state, duration);
end

function state = coefficients(state, duration)
delta = state.TargetPose - state.StartPose;
state.C0 = state.StartPose;
state.C1 = duration*state.StartVelocity;
state.C2 = 0.5*duration^2*state.StartAcceleration;
state.C3 = 10*delta - 6*state.C1 - 1.5*duration^2*state.StartAcceleration;
state.C4 = -15*delta + 8*state.C1 + 1.5*duration^2*state.StartAcceleration;
state.C5 = 6*delta - 3*state.C1 - 0.5*duration^2*state.StartAcceleration;
end

function [position, velocity, acceleration] = evaluate(state, simTime)
if state.Duration <= 0 || simTime - state.StartTime >= state.Duration
    position = state.TargetPose;
    velocity = zeros(size(state.TargetPose));
    acceleration = zeros(size(state.TargetPose));
    return
end
u = max(0, (simTime - state.StartTime)/state.Duration);
duration = state.Duration;
position = state.C0 + state.C1*u + state.C2*u^2 + state.C3*u^3 + ...
    state.C4*u^4 + state.C5*u^5;
velocity = (state.C1 + 2*state.C2*u + 3*state.C3*u^2 + ...
    4*state.C4*u^3 + 5*state.C5*u^4)/duration;
acceleration = (2*state.C2 + 6*state.C3*u + 12*state.C4*u^2 + ...
    20*state.C5*u^3)/duration^2;
end
