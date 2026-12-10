classdef DigitalTwinEvaluator
    % DigitalTwinEvaluator Benchmarks CV, CTRV, QNX Baseline, Fixed Age-Comp CTRV,
    % and Uncertainty-Aware CTRV against Digital Twin ground truth over single runs
    % or multi-scenario batch Monte Carlo sweeps.

    methods (Static)
        function runOut = runSingleScenario(simCfg, durationS)
            % runSingleScenario Execute full closed-loop Digital Twin simulation and log metrics.
            if nargin < 2 || isempty(durationS)
                durationS = 4.0;
            end
            roadType = "Sinusoidal";
            ampM = 10.0; scaleL = 25.0; radM = 60.0;
            if isfield(simCfg, 'RoadType'), roadType = simCfg.RoadType; end
            if isfield(simCfg, 'AmplitudeM'), ampM = simCfg.AmplitudeM; end
            if isfield(simCfg, 'ScaleLengthM'), scaleL = simCfg.ScaleLengthM; end
            if isfield(simCfg, 'CurveRadiusM'), radM = simCfg.CurveRadiusM; end

            road  = CurvedRoadModel(roadType, ampM, scaleL, radM);
            plant = VehicleTwinPlant(road, simCfg);
            chan  = V2VChannelSimulator(simCfg);
            pred  = TrajectoryPredictor();
            if isfield(simCfg, 'CollisionThresholdM')
                pred.CollisionThresholdM = simCfg.CollisionThresholdM;
            end

            nSteps = round(durationS / plant.TimeStepS);
            modelNames = {'CV', 'CTRV_Raw', 'CTRV_QNX_Baseline', 'CTRV_Fixed', 'CTRV_Uncertainty'};

            logs = struct();
            logs.TimeS            = zeros(nSteps, 1);
            logs.TrueMinSepM      = zeros(nSteps, 1);
            logs.TrueClosestTS    = zeros(nSteps, 1);
            logs.TrueCollision    = false(nSteps, 1);
            logs.LOSBlocked       = false(nSteps, 1);
            logs.AgeA_ms          = nan(nSteps, 1);
            logs.AgeB_ms          = nan(nSteps, 1);

            for m = 1:numel(modelNames)
                mn = modelNames{m};
                logs.([mn '_MinSepM'])   = nan(nSteps, 1);
                logs.([mn '_SepErrM'])   = nan(nSteps, 1);
                logs.([mn '_ADE_M'])     = nan(nSteps, 1);
                logs.([mn '_FDE_M'])     = nan(nSteps, 1);
                logs.([mn '_Warning'])   = false(nSteps, 1);
            end

            for k = 1:nSteps
                if k > 1
                    plant.step();
                end
                tNow = plant.SimTimeS;
                [pkts, ~] = chan.step(tNow, plant.StateA, plant.StateB);
                for p = 1:numel(pkts)
                    pred.updateFromPacket(pkts(p), tNow);
                end

                [futA, futB, trueMinSep, trueClosestT, ~] = plant.lookaheadGroundTruth(pred.PredictionHorizonS);
                res = pred.evaluateAllModels(tNow, true);

                logs.TimeS(k)         = tNow;
                logs.TrueMinSepM(k)   = trueMinSep;
                logs.TrueClosestTS(k) = trueClosestT;
                logs.TrueCollision(k) = (trueMinSep <= pred.CollisionThresholdM);
                logs.LOSBlocked(k)    = plant.isCurrentLOSBlocked();

                if res.Ready
                    logs.AgeA_ms(k) = res.AgeA_S * 1000.0;
                    logs.AgeB_ms(k) = res.AgeB_S * 1000.0;

                    for m = 1:numel(modelNames)
                        mn = modelNames{m};
                        mr = res.(mn);
                        errA = vecnorm(mr.TrajA - futA, 2, 2);
                        errB = vecnorm(mr.TrajB - futB, 2, 2);
                        logs.([mn '_MinSepM'])(k) = mr.MinSepM;
                        logs.([mn '_SepErrM'])(k) = abs(mr.MinSepM - trueMinSep);
                        logs.([mn '_ADE_M'])(k)   = 0.5 * (mean(errA) + mean(errB));
                        logs.([mn '_FDE_M'])(k)   = 0.5 * (errA(end) + errB(end));
                        logs.([mn '_Warning'])(k) = mr.Warning;
                    end
                end
            end

            logTable = struct2table(logs);
            summaryTable = DigitalTwinEvaluator.summarizeModels(logTable, modelNames);

            runOut = struct();
            runOut.Logs         = logTable;
            runOut.Summary      = summaryTable;
            runOut.PlantHistory = plant.History;
            runOut.ChannelStats = struct( ...
                'SentA', chan.PacketsSentA, 'DroppedA', chan.PacketsDroppedA, ...
                'SentB', chan.PacketsSentB, 'DroppedB', chan.PacketsDroppedB);
        end

        function summaryTable = summarizeModels(logTable, modelNames)
            nM = numel(modelNames);
            ModelName    = strings(nM, 1);
            MeanSepErrM  = zeros(nM, 1);
            MeanADE_M    = zeros(nM, 1);
            MeanFDE_M    = zeros(nM, 1);
            AccuracyPct  = zeros(nM, 1);
            FalsePosPct  = zeros(nM, 1);
            MissedPct    = zeros(nM, 1);
            WarnLeadS    = nan(nM, 1);

            valid = ~isnan(logTable.AgeA_ms);
            yTrue = logTable.TrueCollision(valid);

            % Find ground-truth closest approach absolute time in the run
            [~, cIdx] = min(logTable.TrueMinSepM);
            tCollAbs  = logTable.TimeS(cIdx) + logTable.TrueClosestTS(cIdx);

            for m = 1:nM
                mn = modelNames{m};
                ModelName(m)   = string(mn);
                MeanSepErrM(m) = mean(logTable.([mn '_SepErrM'])(valid), 'omitnan');
                MeanADE_M(m)   = mean(logTable.([mn '_ADE_M'])(valid), 'omitnan');
                MeanFDE_M(m)   = mean(logTable.([mn '_FDE_M'])(valid), 'omitnan');

                yPred = logTable.([mn '_Warning'])(valid);
                if ~isempty(yTrue)
                    AccuracyPct(m) = 100.0 * mean(yPred == yTrue);
                    negMask = ~yTrue;
                    posMask = yTrue;
                    if any(negMask)
                        FalsePosPct(m) = 100.0 * mean(yPred(negMask));
                    end
                    if any(posMask)
                        MissedPct(m) = 100.0 * mean(~yPred(posMask));
                    end
                end

                wIdx = find(logTable.([mn '_Warning']), 1, 'first');
                if ~isempty(wIdx)
                    WarnLeadS(m) = tCollAbs - logTable.TimeS(wIdx);
                end
            end

            summaryTable = table(ModelName, MeanSepErrM, MeanADE_M, MeanFDE_M, ...
                AccuracyPct, FalsePosPct, MissedPct, WarnLeadS);
        end

        function batchTable = runBatchSweep(baseCfg)
            % runBatchSweep Run multi-factor ablation over delay, GPS noise, and lane offset.
            if nargin < 1 || isempty(baseCfg)
                baseCfg = struct();
            end
            delays = [20, 120, 250];
            gpsSigmas = [0.0, 1.0, 2.5];
            laneOffsets = [0.0, 4.5]; % 0.0 m = Head-On Collision | 4.5 m = Safe Opposing Lane Pass

            rows = {};
            rng(7, 'twister');
            for d = delays
                for g = gpsSigmas
                    for lo = laneOffsets
                        cfg = baseCfg;
                        cfg.DelayMeanMsA = d;
                        cfg.DelayMeanMsB = d + 20;
                        cfg.GpsSigmaM    = g;
                        cfg.LaneOffsetB  = lo;
                        out = DigitalTwinEvaluator.runSingleScenario(cfg, 3.0);
                        st = out.Summary;
                        st.DelayMsA    = repmat(d, height(st), 1);
                        st.GpsSigmaM   = repmat(g, height(st), 1);
                        st.Scenario    = repmat(string(ternary(lo == 0, "HeadOn_Collision", "Safe_AdjacentLane")), height(st), 1);
                        rows{end+1} = st; %#ok<AGROW>
                    end
                end
            end
            batchTable = vertcat(rows{:});
        end

        function [T, titleText] = recordedExperiment(name)
            % Exact transcription of the supplied experimental-observations DOCX.
            % Values are reported measurements, not a fresh MATLAB/RTOS execution.
            name = string(name);
            switch name
                case "Delay and packet counts"
                    DelayMs=[0;100;200;300;400]; AgeA_s=[.034;.034;.023;.027;.057];
                    AgeB_s=[.034;.134;.223;.327;.457]; SentA=[150;150;150;150;150];
                    SentB=[150;149;148;147;146]; TailNotEmittedA=zeros(5,1); TailNotEmittedB=150-SentB;
                    T=table(DelayMs,AgeA_s,AgeB_s,AgeB_s-AgeA_s,SentA,SentB,TailNotEmittedA,TailNotEmittedB, ...
                        'VariableNames',{'ArtificialDelayMs','AgeA_s','AgeB_s','AgeDifference_s','SentA','SentB','TailNotEmittedA','TailNotEmittedB'});
                    titleText="Recorded delay sweep · CV/CPA baseline";
                case "Stale-timeout boundary"
                    Sample=(1:5)'; AgeA_s=[.057;.105;.050;.106;.054]; AgeB_s=[.457;.505;.450;.506;.454];
                    Status=["CLEAR";"STALE";"CLEAR";"STALE";"CLEAR"];
                    T=table(Sample,AgeA_s,AgeB_s,Status);
                    titleText="Recorded 500 ms timeout boundary · CV/CPA baseline";
                case "20% packet loss"
                    Vehicle=["A";"B"]; Generated=[150;150]; Dropped=[30;30]; Sent=[120;120]; TxErrors=[0;0];
                    T=table(Vehicle,Generated,Dropped,Sent,TxErrors);
                    titleText="Recorded 20% packet-loss run · CV/CPA baseline";
                case "Burst blackout and recovery"
                    Phase=["Before blackout";"During blackout";"After recovery"];
                    AgeA_s=[.046;.046;.046]; AgeB_s=[NaN;.543;NaN]; Status=["Active";"STALE";"Reassessing"];
                    T=table(Phase,AgeA_s,AgeB_s,Status);
                    titleText="Recorded burst-loss behavior · CV/CPA baseline";
                case "Head-on collision stages"
                    Stage=["Initial approach";"Approaching";"Predicted collision";"After passing"];
                    MinSeparationM=[23.46;3.19;0;4.64]; TTC_s=[5;5;NaN;0]; Status=["CLEAR";"HIGH";"HIGH";"CLEAR"];
                    T=table(Stage,MinSeparationM,TTC_s,Status);
                    titleText="Recorded collision sequence · 300 ms delay · CV/CPA baseline";
                case "RTOS timing summary"
                    Metric=["Cycle rate (Hz)";"Cycle period (ms)";"Prediction horizon (s)";"Stale timeout (ms)";"Collision threshold (m)";"Cycles at 400 ms delay";"Missed releases";"Malformed/out-of-order packets";"Calculation time min (ms)";"Calculation time max (ms)"];
                    Value=[20;50;5;500;4;2000;0;0;.001;.002];
                    T=table(Metric,Value);
                    titleText="Recorded RTOS timing observations · not a hard real-time guarantee";
                otherwise
                    error('DigitalTwinEvaluator:UnknownRecordedExperiment','Unknown recorded experiment: %s',name);
            end
            T.Properties.Description = 'Transcribed from Experimental Observations and Results(timestamp).docx; representative recorded values, not rerun measurements.';
        end
    end
end

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end
