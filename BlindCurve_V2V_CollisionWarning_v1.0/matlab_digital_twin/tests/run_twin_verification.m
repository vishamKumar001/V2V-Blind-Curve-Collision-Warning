% run_twin_verification.m - End-to-end verification for the Blind Curved-Road V2V Digital Twin.
projectRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(projectRoot);
addpath(fullfile(projectRoot, 'src'));

fprintf('=== 1. Verifying Sinusoidal Road Geometry & Blind LOS ===\n');
road = CurvedRoadModel("Sinusoidal", 10.0, 25.0, 60.0);
[ax, ay, ah, ~, aw] = road.stateAtX(40.0, 15.0, -1, 0.0);
[bx, by, bh, ~, bw] = road.stateAtX(-40.0, 12.0, +1, 0.0);
fprintf('Vehicle A @ x=40 : (%.2f, %.2f), heading=%.2f deg, omega=%.4f rad/s\n', ax, ay, ah, aw);
fprintf('Vehicle B @ x=-40: (%.2f, %.2f), heading=%.2f deg, omega=%.4f rad/s\n', bx, by, bh, bw);
assert(abs(ay - 9.9957) < 0.01, 'Unexpected A Y');
assert(abs(ah - 179.33) < 0.05, 'Unexpected A heading');
assert(abs(bh - 359.33) < 0.05, 'Unexpected B heading');
assert(road.isLOSBlocked(ax, ay, bx, by), 'Expected blind-curve LOS to be blocked at x=+-40');

fprintf('\n=== 1b. Verifying Hairpin Route and Lane Geometry ===\n');
hairpin = CurvedRoadModel("Hairpin", 10.0, 25.0, 22.0);
[hx, hy, hh] = hairpin.stateAtX(pi*22.0/2, 8.0, +1, 0.0);
assert(abs(hx) < 1e-9 && abs(hy-22.0) < 1e-9, 'Hairpin apex geometry mismatch.');
assert(abs(hh-180.0) < 1e-9, 'Hairpin tangent heading mismatch.');
[~, hyLane] = hairpin.stateAtX(pi*22.0/2, 8.0, +1, 3.5);
assert(abs(hyLane-(22.0-3.5)) < 1e-9, 'Hairpin lane offset mismatch.');
[~, ~, ~, ~, ~, sNext] = hairpin.stepAlongRoad(10.0, 8.0, +1, 0.0, 0.1);
assert(abs(sNext-10.8) < 1e-9, 'Hairpin path-distance stepping mismatch.');

fprintf('\n=== 1c. Verifying recorded experiments and virtual response ===\n');
[delayObs,~]=DigitalTwinEvaluator.recordedExperiment('Delay and packet counts');
assert(height(delayObs)==5 && delayObs.SentB(5)==146 && delayObs.TailNotEmittedB(5)==4, ...
    'Recorded delay observations were not transcribed correctly.');
[lossObs,~]=DigitalTwinEvaluator.recordedExperiment('20% packet loss');
assert(all(lossObs.Sent==120) && all(lossObs.TxErrors==0), 'Recorded packet-loss observations mismatch.');
brakePlant=VehicleTwinPlant(road); virtualBrake=VirtualWarningResponse();
virtualBrake.ReactionTimeS=0.04; speedBefore=brakePlant.StateA.Speed;
for bi=1:6
    virtualBrake.step(brakePlant,"HIGH",true); brakePlant.step();
end
assert(virtualBrake.Active && brakePlant.StateA.Speed<speedBefore, 'Virtual brake did not alter twin vehicle speed.');
speedAfterHigh=brakePlant.StateA.Speed;
virtualBrake.step(brakePlant,"STALE",true);
assert(virtualBrake.Active && brakePlant.StateA.Speed<speedAfterHigh, 'Stale input did not hold active virtual brake.');
virtualBrake.step(brakePlant,"CLEAR",true);
assert(~virtualBrake.Active, 'Fresh CLEAR did not release virtual response.');

fprintf('\n=== 1e. Verifying Safety Path Planner & Driver Avoidance ===\n');
arcRoad = CurvedRoadModel("CircularArc", 10.0, 25.0, 60.0);
basePlant = VehicleTwinPlant(arcRoad);
avoidPlant = VehicleTwinPlant(arcRoad);
avoidChan = V2VChannelSimulator();
avoidPred = TrajectoryPredictor();
driverResp = VirtualWarningResponse();
driverResp.Mode = "FollowSafetyPath";
driverResp.ReactionTimeS = 0.25;

minBaseSep = Inf;
minAvoidSep = Inf;
planSeen = false;
for k = 1:180
    basePlant.step();
    minBaseSep = min(minBaseSep, basePlant.currentSeparation());

    avoidPlant.step();
    tNow = avoidPlant.SimTimeS;
    [pkts, ~] = avoidChan.step(tNow, avoidPlant.StateA, avoidPlant.StateB);
    for pk = 1:numel(pkts)
        avoidPred.updateFromPacket(pkts(pk), tNow);
    end
    pRes = avoidPred.evaluateAllModels(tNow, true);
    sPlan = SafetyPathPlanner.planForVehicleA(arcRoad, avoidPlant.StateA, pRes, driverResp.ReactionTimeS);
    if sPlan.Needed && sPlan.Available
        planSeen = true;
        assert(abs(sPlan.TargetLaneOffsetM) <= arcRoad.RoadHalfWidthM - arcRoad.VehicleWidthM/2, ...
            'Safety path exceeded road boundary!');
    end
    statusStr = "CLEAR";
    if pRes.Ready && (pRes.CTRV_Fixed.Warning || pRes.CTRV_Uncertainty.Warning)
        statusStr = "HIGH";
    end
    driverResp.step(avoidPlant, statusStr, true, sPlan);
    minAvoidSep = min(minAvoidSep, avoidPlant.currentSeparation());
end
fprintf('Head-on CircularArc Min Sep: No Action = %.2f m | Safety Path Followed = %.2f m\n', ...
    minBaseSep, minAvoidSep);
assert(planSeen, 'Expected SafetyPathPlanner to recommend an available avoidance path.');
assert(minBaseSep < 1.0, 'Baseline head-on scenario should collide.');
% Left-hand traffic (SafetyPathPlanner.TrafficSide = "LEFT"): A escapes
% towards its own kerb, i.e. a negative lane offset.
if SafetyPathPlanner.TrafficSide == "LEFT"
    kerbOk = avoidPlant.StateA.LaneOffset < -1.5;
else
    kerbOk = avoidPlant.StateA.LaneOffset > 1.5;
end
assert(minAvoidSep > 2.05 && kerbOk, ...
    'Driver following Safety Path did not clear oncoming vehicle safely on the kerb side.');

fprintf('\n=== 1d. Verifying channel timestamp survives simulated delay ===\n');
timestampChannel = V2VChannelSimulator();
timestampChannel.TxPeriodS = 0.10;
timestampChannel.DelayMeanMsA = 100.0;
timestampChannel.DelayMeanMsB = 100.0;
timestampChannel.JitterStdMs = 0.0;
timestampChannel.PacketLossProbA = 0.0;
timestampChannel.PacketLossProbB = 0.0;
testStateA = struct('ID',"VEHICLE_A",'X',1.0,'Y',2.0,'Speed',10.0,'Heading',90.0,'YawRate',0.0);
testStateB = struct('ID',"VEHICLE_B",'X',5.0,'Y',6.0,'Speed',10.0,'Heading',270.0,'YawRate',0.0);
[delayed0,~] = timestampChannel.step(0.10,testStateA,testStateB,@() uint64(123456789));
assert(isempty(delayed0),'100 ms packets should not be delivered at their generation instant.');
[delayed1,~] = timestampChannel.step(0.20,testStateA,testStateB,@() uint64(987654321));
assert(numel(delayed1)==2 && all([delayed1.GenerationTimeNs]==uint64(123456789)), ...
    'Packet generation timestamp changed while traversing the simulated delay queue.');

fprintf('\n=== 2. Verifying UDP Loopback & QNX Packet Format ===\n');
rxSock = udpport("datagram", "IPV4", "LocalHost", "127.0.0.1");
rxPort = rxSock.LocalPort;
bridge = QNXUdpBridge("127.0.0.1", rxPort);
bridge.Enabled = true;
bridge.ClockSynced = true; % Loopback tests use a supplied synthetic timestamp.

pktA = struct('VehicleID', "VEHICLE_A", 'Seq', 1, 'TxTimeS', 0.1, ...
    'X', ax, 'Y', ay, 'Speed', 15.0, 'Heading', ah, 'GpsSigmaM', 0.0, ...
    'GenerationTimeNs', uint64(100000000));
pktWrap = struct('VehicleID', "VEHICLE_B", 'Seq', 2, 'TxTimeS', 0.1, ...
    'X', bx, 'Y', by, 'Speed', 12.0, 'Heading', 359.999, 'GpsSigmaM', 0.0, ...
    'GenerationTimeNs', uint64(100000000));

assert(bridge.sendPacket(pktA), 'UDP send A failed');
assert(bridge.sendPacket(pktWrap), 'UDP send wrap failed');
pause(0.05);
dg = read(rxSock, 2, "uint8");
assert(numel(dg) == 2, 'Expected 2 UDP datagrams on loopback.');
msg1 = char(dg(1).Data);
msg2 = char(dg(2).Data);
fprintf('Loopback RX 1: %s\n', msg1);
fprintf('Loopback RX 2: %s\n', msg2);
parts2 = split(string(msg2), ',');
assert(numel(parts2) == 7, 'QNX packet must contain exactly 7 comma-separated fields.');
vals2 = str2double(parts2(2:6));
assert(vals2(1) == 2 && vals2(5) >= 0.0 && vals2(5) < 360.0, 'QNX sequence/heading validation failed.');
assert(str2double(parts2(7)) == 100000000, 'QNX generation timestamp mismatch.');
clear rxSock bridge;

fprintf('\n=== 2b. Verifying QNX warning, diagnostic, and clock-sync parsing ===\n');
rxBridge=QNXUdpBridge(); rxBridge.SyncNonce=uint64(7); rxBridge.PendingSyncT1=uint64(1000000000);
assert(rxBridge.ingestDatagram(5000,"TIME_SYNC_REPLY,7,1000000000,2000000000,2000100000",uint64(1100000000)), ...
    'QNX monotonic clock exchange was not accepted.');
assert(rxBridge.ClockSynced && abs(rxBridge.ClockOffsetNs-950050000)<1 && abs(rxBridge.ClockRttMs-99.9)<0.01, ...
    'QNX clock offset/round-trip mapping mismatch.');
assert(rxBridge.ingestDatagram(5001,"V2V_WARNING,VEHICLE_A,VEHICLE_B,HIGH,4.250,0.600,0.080,0.110",uint64(1200000000)), ...
    'QNX warning datagram was not accepted.');
assert(rxBridge.LastWarning.Status=="HIGH" && abs(rxBridge.LastWarning.MinDistanceM-4.25)<1e-9, ...
    'QNX warning fields were not decoded correctly.');
assert(rxBridge.ingestDatagram(5002,"CTRV_PRED,21,2000000000,0.500,3,1000000000,0.100,10.1,4.0,4,1000001000,0.101,11.2,5.0",uint64(1300000000)), ...
    'QNX CTRV diagnostic datagram was not accepted.');
assert(rxBridge.LastDiagnostic.Cycle==21 && abs(rxBridge.LastDiagnostic.XB-11.2)<1e-9, ...
    'QNX diagnostic fields were not decoded correctly.');
assert(rxBridge.ingestDatagram(5001,"V2V_SAFETY_PATH,VEHICLE_A,RIGHT,2.200,2.800,3.150",uint64(1350000000)), ...
    'QNX safety path datagram was not accepted.');
assert(rxBridge.LastSafetyPath.Valid && rxBridge.LastSafetyPath.Direction=="RIGHT" && ...
    abs(rxBridge.LastSafetyPath.LatShiftM-2.2)<1e-9, 'QNX safety path fields mismatch.');
delete(rxBridge);

fprintf('\n=== 2c. Verifying QNX-mode display helpers and clock-sync filtering ===\n');
qb=QNXUdpBridge();
% Clock sync: first reply accepted (RTT 99.9 ms), a slower one ignored, a faster one accepted.
qb.SyncNonce=uint64(1); qb.PendingSyncT1=uint64(1000000000);
assert(qb.ingestDatagram(5000,"TIME_SYNC_REPLY,1,1000000000,2000000000,2000100000",uint64(1100000000)), ...
    'First clock-sync reply should be accepted.');
off1=qb.ClockOffsetNs;
qb.SyncNonce=uint64(2); qb.PendingSyncT1=uint64(1200000000);
assert(~qb.ingestDatagram(5000,"TIME_SYNC_REPLY,2,1200000000,2150000000,2150000000",uint64(1500000000)), ...
    'A reply with a much larger RTT (300 ms) should be ignored.');
assert(qb.ClockOffsetNs==off1 && qb.SyncRepliesIgnored==1, 'Ignored reply must not change the offset.');
qb.SyncNonce=uint64(3); qb.PendingSyncT1=uint64(1600000000);
assert(qb.ingestDatagram(5000,"TIME_SYNC_REPLY,3,1600000000,2551000000,2551000000",uint64(1602000000)), ...
    'A reply with a smaller RTT (2 ms) should be accepted.');
assert(abs(qb.ClockRttMs-2.0)<1e-9 && abs(qb.ClockOffsetNs-950000000)<1, 'Low-RTT offset not applied.');
% Warning snapshot: WAITING -> fresh HIGH.
assert(qb.warningSnapshot(0.5).Status=="WAITING", 'Snapshot should be WAITING before any warning.');
nowNs=qb.localMonotonicNowNs();
qb.ingestDatagram(5001,"V2V_WARNING,VEHICLE_A,VEHICLE_B,HIGH,2.000,1.618,0.303,0.303",nowNs);
snap=qb.warningSnapshot(0.5);
assert(snap.Fresh && snap.Status=="HIGH" && abs(snap.TtcS-1.618)<1e-9, 'Fresh QNX HIGH not reported.');
% Predicted path: needs all three horizons from the same cycle.
assert(isempty(qb.qnxPredictedPath(0.5)), 'Path must be empty before diagnostics arrive.');
qb.ingestDatagram(5002,"CTRV_PRED,9,1,1.000,4,1,0.30,10,1,4,1,0.30,-10,-1",nowNs);
qb.ingestDatagram(5002,"CTRV_PRED,9,1,2.000,4,1,0.30,0,1,4,1,0.30,0,-1",nowNs);
assert(isempty(qb.qnxPredictedPath(0.5)), 'Incomplete cycle must not be drawn.');
qb.ingestDatagram(5002,"CTRV_PRED,9,1,5.000,4,1,0.30,-40,1,4,1,0.30,40,-1",nowNs);
[pA,pB,hz]=qb.qnxPredictedPath(0.5);
assert(isequal(size(pA),[3 2]) && isequal(hz',[1 2 5]) && pA(3,1)==-40 && pB(3,1)==40, ...
    'QNX predicted path not assembled from the three horizons.');
delete(qb);

socketProbe=QNXUdpBridge("127.0.0.1",5000);
assert(socketProbe.openSocket(),sprintf('Could not open QNX UDP sockets: %s',socketProbe.LastError));
assert(isvalid(socketProbe.Socket) && isvalid(socketProbe.WarningSocket) && isvalid(socketProbe.DiagnosticSocket), ...
    'QNX sender/warning/diagnostic sockets were not all opened.');
delete(socketProbe);

fprintf('\n=== 3. Model Comparison (Sinusoidal & CircularArc) ===\n');
outSin = DigitalTwinEvaluator.runSingleScenario(struct('RoadType', "Sinusoidal", ...
    'DelayMeanMsA', 120, 'DelayMeanMsB', 140, 'GpsSigmaM', 0.5), 3.0);
disp(outSin.Summary);

outArc = DigitalTwinEvaluator.runSingleScenario(struct('RoadType', "CircularArc", ...
    'DelayMeanMsA', 120, 'DelayMeanMsB', 140, 'GpsSigmaM', 0.5), 3.0);
disp(outArc.Summary);

fprintf('\n=== 4. Batch Parameter Sweep (18 Scenarios) ===\n');
bt = DigitalTwinEvaluator.runBatchSweep(struct('RoadType', "CircularArc"));
fprintf('Batch sweep rows: %d\n', height(bt));
assert(height(bt) == 18 * 5, 'Expected 90 rows in batch sweep.');

fprintf('\n=== 5. Verifying Digital Twin App UI & Screenshots ===\n');
app = V2VDigitalTwinApp('ProjectRoot', projectRoot, 'Visible', 'off');
app.configureScenario('Hairpin', 4, 6);
for vehicleCount=[2 3 4 12]
    app.configureScenario('Sinusoidal', 2, vehicleCount);
    visibleCars=findall(app.ScenarioAxes,'Type','patch','Tag','TwinVehicle');
    assert(numel(visibleCars)==vehicleCount, ...
        'Scenario preview must render exactly the selected number of vehicles.');
end
app.configureScenario('Hairpin', 4, 6);
assert(app.Road.RoadType == "Hairpin" && abs(app.Road.RoadHalfWidthM-7.2) < 1e-9, ...
    'App scenario controls did not apply Hairpin/four-lane configuration.');
assert(app.VehicleCountSpin.Value==6 && numel(app.Fleet.Extra)==4, ...
    'Offline fleet size did not create the requested additional vehicles.');
[fleetGap,fleetID1,fleetID2]=app.Fleet.nearestPair(app.Plant.StateA,app.Plant.StateB);
assert(isfinite(fleetGap) && strlength(fleetID1)>0 && strlength(fleetID2)>0, ...
    'Offline fleet nearest-pair monitor did not return a valid pair.');
fleetPosBefore=vertcat(app.Fleet.Extra.XQuery);
app.stepSimulation(20);
assert(any(abs(vertcat(app.Fleet.Extra.XQuery)-fleetPosBefore)>1e-6), ...
    'Offline fleet vehicles did not advance during simulation.');
app.refreshUI();
assert(all(ismember({'QnxStatus','QnxMinSepM','QnxTcpaS','TxIntervalAS','ClockOffsetMs'}, ...
    app.LiveLogs.Properties.VariableNames)) && all(app.LiveLogs.QnxStatus=="OFFLINE"), ...
    'Live log must carry QNX columns (OFFLINE in offline mode).');
app.runBatch();
app.ExperimentDrop.Value='Delay and packet counts';
app.showSelectedRecordedExperiment();
assert(istable(app.BatchTable.Data) && height(app.BatchTable.Data)==5 && ...
    app.BatchTable.Data.TailNotEmittedB(5)==4, 'Experiments tab did not load recorded delay observations.');
app.configureScenario('Sinusoidal', 2, 2); % Restore launch defaults for reference screenshots.
app.stepSimulation(25); % Advance to ~0.68 s so CTRV + Safety Path warning are both active in screenshot
app.refreshUI();
shotDir = fullfile(projectRoot, 'tests', 'screenshots');
oldShots=dir(fullfile(shotDir,'*.png'));
for si=1:numel(oldShots), delete(fullfile(shotDir,oldShots(si).name)); end
app.exportTabScreenshots(shotDir);
delete(app);

shots = dir(fullfile(shotDir, '*.png'));
assert(numel(shots) == 4, 'Expected 4 screenshots (scenario, live, model lab, experiments).');
fprintf('ALL V2V DIGITAL TWIN CHECKS PASSED (%d screens saved).\n', numel(shots));
