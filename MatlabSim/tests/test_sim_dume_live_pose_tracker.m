function tests = test_sim_dume_live_pose_tracker
tests = functiontests(localfunctions);
end

function testInitializationHoldsPoseAndWaits(testCase)
target = (1:9)';
[state, position, velocity, acceleration] = ...
    sim_dume_live_pose_tracker([], target, 100, 0, 0.002);
verifyEqual(testCase, position, target);
verifyEqual(testCase, velocity, zeros(9,1));
verifyEqual(testCase, acceleration, zeros(9,1));
verifyEqual(testCase, state.Duration, 0);
end

function testNewestPoseStartsSmoothMoveImmediately(testCase)
[state, ~, ~, ~] = sim_dume_live_pose_tracker([], zeros(9,1), 200, 0, 0.002);
target = ones(9,1);
[state, position, velocity, acceleration] = ...
    sim_dume_live_pose_tracker(state, target, 200.005, 0.002, 0.002);
verifyEqual(testCase, state.TargetPose, target);
verifyEqual(testCase, state.StartTime, 0.002, 'AbsTol', 0);
verifyEqual(testCase, state.Duration, 0.01, 'AbsTol', 0);
verifyEqual(testCase, position, zeros(9,1), 'AbsTol', 0);
verifyEqual(testCase, velocity, zeros(9,1), 'AbsTol', 0);
verifyEqual(testCase, acceleration, zeros(9,1), 'AbsTol', 0);
[~, settled, velocity, acceleration] = ...
    sim_dume_live_pose_tracker(state, target, 200.005, 0.012, 0.002);
verifyEqual(testCase, settled, target, 'AbsTol', 1e-12);
verifyEqual(testCase, velocity, zeros(9,1), 'AbsTol', 1e-12);
verifyEqual(testCase, acceleration, zeros(9,1), 'AbsTol', 1e-12);
end

function testRetargetPreservesCurrentKinematics(testCase)
[state, ~, ~, ~] = sim_dume_live_pose_tracker([], zeros(9,1), 300, 0, 0.002);
current = 0.25*ones(9,1);
currentVelocity = 0.5*ones(9,1);
currentAcceleration = 2*ones(9,1);
[state, position, velocity, acceleration] = sim_dume_live_pose_tracker( ...
    state, ones(9,1), 300.02, 0.004, 0.002, ...
    current, currentVelocity, currentAcceleration);
verifyEqual(testCase, position, current, 'AbsTol', 0);
verifyEqual(testCase, velocity, currentVelocity, 'AbsTol', 0);
verifyEqual(testCase, acceleration, currentAcceleration, 'AbsTol', 0);
verifyEqual(testCase, state.TargetPose, ones(9,1));
end

function testStaleTimestampCannotReplaceNewestPose(testCase)
[state, ~, ~, ~] = sim_dume_live_pose_tracker([], zeros(9,1), 400, 0, 0.002);
[state, ~, ~, ~] = sim_dume_live_pose_tracker( ...
    state, ones(9,1), 400.1, 0.002, 0.002);
[state, position, ~, ~] = sim_dume_live_pose_tracker( ...
    state, -ones(9,1), 400.05, 0.004, 0.002);
verifyEqual(testCase, state.TargetPose, ones(9,1));
verifyGreaterThanOrEqual(testCase, min(position), 0);
verifyLessThanOrEqual(testCase, max(position), 1);
end

function testNewestRapidUpdateReplacesEarlierTarget(testCase)
[state, ~, ~, ~] = sim_dume_live_pose_tracker([], zeros(9,1), 500, 0, 0.002);
[state, ~, ~, ~] = sim_dume_live_pose_tracker( ...
    state, ones(9,1), 500.01, 0.002, 0.002);
[state, ~, ~, ~] = sim_dume_live_pose_tracker( ...
    state, 2*ones(9,1), 500.02, 0.004, 0.002, ...
    0.25*ones(9,1), ones(9,1), zeros(9,1));
[state, position, ~, ~] = sim_dume_live_pose_tracker( ...
    state, 3*ones(9,1), 500.03, 0.006, 0.002, ...
    0.5*ones(9,1), ones(9,1), zeros(9,1));
verifyEqual(testCase, state.TargetPose, 3*ones(9,1));
verifyEqual(testCase, state.StartPose, 0.5*ones(9,1));
verifyEqual(testCase, state.StartTime, 0.006, 'AbsTol', 0);
verifyEqual(testCase, position, 0.5*ones(9,1), 'AbsTol', 0);
end

function testStablePollDoesNotRestartMove(testCase)
[state, ~, ~, ~] = sim_dume_live_pose_tracker([], zeros(9,1), 600, 0, 0.002);
[state, ~, ~, ~] = sim_dume_live_pose_tracker( ...
    state, ones(9,1), 600.01, 0.002, 0.002);
startTime = state.StartTime;
[state, position, ~, ~] = sim_dume_live_pose_tracker( ...
    state, ones(9,1), 600.01, 0.004, 0.002);
verifyEqual(testCase, state.StartTime, startTime);
verifyNotEqual(testCase, position, ones(9,1));
[~, position, velocity, acceleration] = ...
    sim_dume_live_pose_tracker(state, ones(9,1), 600.01, 0.012, 0.002);
verifyEqual(testCase, position, ones(9,1), 'AbsTol', 1e-12);
verifyEqual(testCase, velocity, zeros(9,1), 'AbsTol', 1e-12);
verifyEqual(testCase, acceleration, zeros(9,1), 'AbsTol', 1e-12);
end
