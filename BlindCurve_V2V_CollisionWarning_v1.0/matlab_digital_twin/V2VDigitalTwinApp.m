classdef V2VDigitalTwinApp < handle
    % V2VDigitalTwinApp Interactive MATLAB R2025b Digital Twin for the QNX-Based
    % Real-Time V2V Blind Curved-Road Collision Warning System.

    properties
        ProjectRoot string
        Road CurvedRoadModel
        Plant VehicleTwinPlant
        Fleet OfflineFleetSimulator
        Channel V2VChannelSimulator
        Predictor TrajectoryPredictor
        Bridge QNXUdpBridge
        VirtualResponse VirtualWarningResponse
        LiveTimer timer

        IsPlaying logical = false
        LiveLogs table
        LastPredRes struct
        LastSafetyPlan struct
        LastFutureA double
        LastFutureB double
        LastTrueMinSep double = NaN
        LastTrueClosestT double = NaN

        % QNX-mode real-time pacing (revision 2026-12-10)
        QnxEpochNs double = NaN          % QNX clock (ns) at simulation time 0
        LastTickTic uint64 = uint64(0)   % tic at the previous timer tick
        SubstepRemainderS double = 0     % wall time not yet simulated
        LastRenderTic uint64 = uint64(0) % tic at the previous redraw
        SimPace double = NaN             % simulated s per wall-clock s
        PaceWindowTic uint64 = uint64(0)
        PaceWindowSimS double = 0

        % UI Handles
        UIFigure matlab.ui.Figure
        TabGroup matlab.ui.container.TabGroup
        ScenarioTab matlab.ui.container.Tab
        LiveTab matlab.ui.container.Tab
        ModelTab matlab.ui.container.Tab
        ExperimentTab matlab.ui.container.Tab

        % Sidebar Controls
        RoadDrop matlab.ui.control.DropDown
        SpeedASpin matlab.ui.control.Spinner
        SpeedBSpin matlab.ui.control.Spinner
        LaneOffsetSpin matlab.ui.control.Spinner
        LaneCountSpin matlab.ui.control.Spinner
        VehicleCountSpin matlab.ui.control.Spinner
        LaneWidthSpin matlab.ui.control.Spinner
        RadiusSpin matlab.ui.control.Spinner
        SpeedASlider matlab.ui.control.Slider
        SpeedBSlider matlab.ui.control.Slider
        SpeedALabel matlab.ui.control.Label
        SpeedBLabel matlab.ui.control.Label
        DelayASpin matlab.ui.control.Spinner
        DelayBSpin matlab.ui.control.Spinner
        LossSpin matlab.ui.control.Spinner
        GpsSigmaSpin matlab.ui.control.Spinner
        QnxIpField matlab.ui.control.EditField
        QnxPortSpin matlab.ui.control.Spinner
        QnxIpLabel matlab.ui.control.Label
        QnxPortLabel matlab.ui.control.Label
        StaleTimeoutSpin matlab.ui.control.Spinner
        RunModeDrop matlab.ui.control.DropDown
        UdpEnableCheck matlab.ui.control.CheckBox
        PlayBtn matlab.ui.control.Button
        LivePauseBtn matlab.ui.control.Button
        UdpStatusLbl matlab.ui.control.Label

        % Tab 1: Live Digital Twin
        KpiTrueSepLbl matlab.ui.control.Label
        KpiPredMinLbl matlab.ui.control.Label
        KpiCollProbLbl matlab.ui.control.Label
        KpiWarnLbl matlab.ui.control.Label
        KpiLosLbl matlab.ui.control.Label
        KpiUdpLbl matlab.ui.control.Label
        SimModeLbl matlab.ui.control.Label
        LinkStateLbl matlab.ui.control.Label
        ScenarioStateLbl matlab.ui.control.Label
        EventStateLbl matlab.ui.control.Label
        MapAxes matlab.ui.control.UIAxes
        TimeSeriesAxes matlab.ui.control.UIAxes
        ScenarioAxes matlab.ui.control.UIAxes
        ScenarioInfoLbl matlab.ui.control.Label

        % Tab 2: Model Comparison
        CompTable matlab.ui.control.Table
        CompErrAxes matlab.ui.control.UIAxes
        CompAdeAxes matlab.ui.control.UIAxes

        % Tab 3: Batch Experiment Runner
        BatchTable matlab.ui.control.Table
        BatchAxes matlab.ui.control.UIAxes
        BatchStatusLbl matlab.ui.control.Label
        ExperimentDrop matlab.ui.control.DropDown
        VirtualBrakeCheck matlab.ui.control.CheckBox
        ResponseModeDrop matlab.ui.control.DropDown
        SafetyAdvisoryLbl matlab.ui.control.Label
        BrakeReactionSpin matlab.ui.control.Spinner
        BrakeDecelSpin matlab.ui.control.Spinner
    end

    methods
        function app = V2VDigitalTwinApp(varargin)
            p = inputParser;
            addParameter(p, 'Visible', 'on');
            addParameter(p, 'ProjectRoot', '');
            parse(p, varargin{:});

            if isempty(p.Results.ProjectRoot)
                app.ProjectRoot = string(fileparts(mfilename('fullpath')));
            else
                app.ProjectRoot = string(p.Results.ProjectRoot);
            end

            addpath(fullfile(app.ProjectRoot, 'src'));
            app.initSimulation();
            app.buildUI(p.Results.Visible);
            app.stepSimulation(10); % Advance 0.18s so 2 BSM packets arrive and CTRV curves populate
            app.refreshLiveTab();
            app.runSingleComparison();
        end

        function initSimulation(app)
            app.Road      = CurvedRoadModel("Sinusoidal", 10.0, 25.0, 60.0);
            app.Plant     = VehicleTwinPlant(app.Road);
            app.Channel   = V2VChannelSimulator();
            app.Predictor = TrajectoryPredictor();
            app.Bridge    = QNXUdpBridge("192.168.93.131", 5000);
            app.VirtualResponse = VirtualWarningResponse();
            app.LiveLogs  = table();
            app.LastPredRes = struct('Ready', false);
            app.LastSafetyPlan = struct('Available', false, 'Needed', false, 'ManeuverLabel', "Keep Lane");
        end

        function stepSimulation(app, numSubSteps)
            % Advance the digital twin. QNX is polled before the virtual
            % driver controller is evaluated, and the controller is called
            % exactly once per simulation substep.
            %
            % QNX mode (revision 2026-12-10): the expensive MATLAB-only work
            % (5 s ground-truth look-ahead, five-model evaluation) runs once
            % per call, on the last substep, and MATLAB's offline safety
            % planner is not run at all (QNX mode never uses it). V2V
            % generation timestamps come from simulation time mapped onto
            % the QNX clock, so they match the vehicle states they carry.
            % Offline mode is unchanged: everything runs on every substep.
            if nargin < 2 || isempty(numSubSteps)
                numSubSteps = 1;
            end
            qnxMode = app.Bridge.Enabled;

            for s = 1:numSubSteps
                % 1) Receive the newest QNX warning/path before control.
                if qnxMode
                    app.Bridge.poll();
                end

                % 2) Apply exactly one advisory-driven response.
                app.applyVirtualDriverResponse();

                % 3) Advance plant and offline fleet.
                if app.Plant.StepCount > 0 || s > 1
                    app.Plant.step();
                end
                tNow = app.Plant.SimTimeS;
                app.Fleet.step(app.Plant.TimeStepS);

                % 4) Generate V2V packets. In QNX mode the generation
                % timestamp is QnxEpochNs + simulation time, captured when
                % the packet is created.
                generationTimeFcn = [];
                if qnxMode && app.Bridge.ClockSynced
                    app.anchorQnxEpoch(tNow);
                    genNs = app.QnxEpochNs + tNow * 1e9;
                    generationTimeFcn = @() uint64(max(1, round(genNs)));
                end
                [pkts, ~] = app.Channel.step( ...
                    tNow, app.Plant.StateA, app.Plant.StateB, generationTimeFcn);

                for k = 1:numel(pkts)
                    app.Predictor.updateFromPacket(pkts(k), tNow);
                    if qnxMode && app.Bridge.ClockSynced && ...
                            isfield(pkts(k), 'GenerationTimeNs') && ...
                            pkts(k).GenerationTimeNs > 0
                        app.Bridge.sendPacket(pkts(k));
                    end
                end

                % 5) Prediction, ground truth and MATLAB advisory.
                heavyStep = ~qnxMode || s == numSubSteps;
                if heavyStep
                    [fA, fB, trueMinSep, trueClosestT, ~] = ...
                        app.Plant.lookaheadGroundTruth(app.Predictor.PredictionHorizonS);
                    res = app.Predictor.evaluateAllModels(tNow, true);
                    if qnxMode
                        % Not drawn or used in QNX mode; skip the planner.
                        plan = struct('Available', false, 'Needed', false, ...
                            'ManeuverLabel', "MATLAB planner off (QNX mode)", ...
                            'Direction', "NONE", ...
                            'TargetLaneOffsetM', app.Plant.StateA.LaneOffset, ...
                            'TargetDecelMps2', 0.0, 'ShiftDurationS', 1.8, ...
                            'PredictedSafeMinSepM', NaN, 'BodyClearanceM', NaN, ...
                            'MaxLatAccelMps2', 0.0, 'PathXY', zeros(0, 2), ...
                            'TimeVec', zeros(0, 1));
                    else
                        plan = SafetyPathPlanner.planForVehicleA( ...
                            app.Road, app.Plant.StateA, res, app.BrakeReactionSpin.Value);
                    end
                    app.LastFutureA = fA;
                    app.LastFutureB = fB;
                    app.LastTrueMinSep = trueMinSep;
                    app.LastTrueClosestT = trueClosestT;
                    app.LastPredRes = res;
                    app.LastSafetyPlan = plan;
                else
                    % QNX mode, intermediate substep: log the latest values.
                    trueMinSep = app.LastTrueMinSep;
                    trueClosestT = app.LastTrueClosestT;
                    res = app.LastPredRes;
                end

                cvMin = NaN;
                qnxMin = NaN;
                fixMin = NaN;
                uncProb = NaN;
                warnTxt = "INIT";
                if isfield(res, 'Ready') && res.Ready
                    cvMin = res.CV.MinSepM;
                    qnxMin = res.CTRV_QNX_Baseline.MinSepM;
                    fixMin = res.CTRV_Fixed.MinSepM;
                    uncProb = res.CTRV_Uncertainty.MaxCollisionProb;
                    if res.CTRV_Fixed.Warning
                        warnTxt = "COLLISION WARNING";
                    elseif res.CTRV_Uncertainty.Warning
                        warnTxt = "UNCERTAINTY PRE-WARN";
                    else
                        warnTxt = "SAFE";
                    end
                end

                % QNX columns are NaN / "OFFLINE" in offline mode so the
                % table has the same columns in both modes.
                qnxStatus = "OFFLINE";
                qnxMinSep = NaN; qnxTcpa = NaN; qnxAgeA = NaN; qnxAgeB = NaN;
                txIntA = NaN; txIntB = NaN; clockOffMs = NaN; clockRttMs = NaN;
                simPace = NaN;
                if qnxMode
                    qs = app.Bridge.warningSnapshot( ...
                        app.StaleTimeoutSpin.Value / 1000);
                    qnxStatus = qs.Status;
                    qnxMinSep = qs.MinDistanceM; qnxTcpa = qs.TtcS;
                    qnxAgeA = qs.AgeAS; qnxAgeB = qs.AgeBS;
                    txIntA = app.Bridge.LastTxIntervalA;
                    txIntB = app.Bridge.LastTxIntervalB;
                    clockOffMs = app.Bridge.ClockOffsetNs / 1e6;
                    clockRttMs = app.Bridge.ClockRttMs;
                    simPace = app.SimPace;
                end

                row = table(tNow, app.Plant.currentSeparation(), ...
                    trueMinSep, trueClosestT, cvMin, qnxMin, fixMin, ...
                    uncProb, app.Plant.isCurrentLOSBlocked(), warnTxt, ...
                    qnxStatus, qnxMinSep, qnxTcpa, qnxAgeA, qnxAgeB, ...
                    txIntA, txIntB, clockOffMs, clockRttMs, simPace, ...
                    'VariableNames', {'TimeS', 'CurrSepM', 'TrueMinSepM', ...
                    'TrueClosestTS', 'CV_MinSepM', 'QNX_Base_MinSepM', ...
                    'CTRV_Fixed_MinSepM', 'MaxCollProb', 'LOSBlocked', ...
                    'WarningStatus', 'QnxStatus', 'QnxMinSepM', 'QnxTcpaS', ...
                    'QnxAgeAS', 'QnxAgeBS', 'TxIntervalAS', 'TxIntervalBS', ...
                    'ClockOffsetMs', 'ClockRttMs', 'SimPace'});
                if isempty(app.LiveLogs)
                    app.LiveLogs = row;
                else
                    app.LiveLogs = [app.LiveLogs; row];
                end
            end

            % Status line, once per call (a UI update per substep is slow).
            if qnxMode
                if app.Bridge.ClockSynced
                    % Sim pace should stay near 1.00x. Packets now leave in
                    % bursts once per timer tick, so the per-packet TX
                    % interval is no longer the pacing measure.
                    app.UdpStatusLbl.Text = sprintf( ...
                        ['QNX clock synced | offset %.2f ms | RTT %.2f ms | ' ...
                        'sim pace %.2fx | RX warning/diag %d/%d'], ...
                        app.Bridge.ClockOffsetNs/1e6, ...
                        app.Bridge.ClockRttMs, ...
                        app.SimPace, ...
                        app.Bridge.WarningsReceived, ...
                        app.Bridge.DiagnosticsReceived);
                else
                    app.UdpStatusLbl.Text = ...
                        'Waiting for QNX clock synchronization; vehicle packets are held.';
                end
            end
        end

        function anchorQnxEpoch(app, tNow)
            % QnxEpochNs maps simulation time onto the QNX monotonic clock:
            % generation time = QnxEpochNs + tNow * 1e9. It is (re)anchored
            % to "now" when unset, when simulation time would run ahead of
            % the QNX clock (bursts such as the 10 reset pre-steps, which QNX
            % would reject as future timestamps), or when it has fallen more
            % than 0.25 s behind (MATLAB stalled; avoids huge packet ages).
            target = double(app.Bridge.qnxMonotonicNowNs()) - tNow * 1e9;
            if isnan(app.QnxEpochNs) || app.QnxEpochNs > target + 5e6 || ...
                    target - app.QnxEpochNs > 0.25e9
                app.QnxEpochNs = target;
            end
        end

        function applyVirtualDriverResponse(app)
            % Select the correct response source. QNX mode must never fall
            % back to MATLAB's LastSafetyPlan; offline mode retains the
            % original MATLAB warning and safety-plan behaviour.
            responsePlan = struct( ...
                'Available', false, ...
                'Needed', false, ...
                'ManeuverLabel', "No fresh advisory", ...
                'TargetLaneOffsetM', app.Plant.StateA.LaneOffset, ...
                'TargetDecelMps2', app.BrakeDecelSpin.Value, ...
                'IsQNX', false);

            if app.Bridge.Enabled
                responseStatus = "STALE";
                if app.Bridge.LastWarning.Valid
                    warningAgeS = double( ...
                        app.Bridge.localMonotonicNowNs() - ...
                        app.Bridge.LastWarning.ReceivedAtNs) / 1e9;
                    if warningAgeS >= 0 && ...
                            warningAgeS <= app.StaleTimeoutSpin.Value / 1000
                        responseStatus = upper(string(app.Bridge.LastWarning.Status));
                    end
                end

                responsePlan.IsQNX = true;
                responsePlan.ManeuverLabel = "No fresh QNX path";
                qsp = app.Bridge.LastSafetyPath;
                if responseStatus == "HIGH" && qsp.Valid
                    pathAgeS = double( ...
                        app.Bridge.localMonotonicNowNs() - ...
                        qsp.ReceivedAtNs) / 1e9;
                    if pathAgeS >= 0 && ...
                            pathAgeS <= app.StaleTimeoutSpin.Value / 1000
                        responsePlan.Available = true;
                        responsePlan.Needed = true;
                        % QNX LatShiftM is relative to the vehicle's current
                        % lateral offset. VirtualWarningResponse latches this
                        % target once for the current HIGH event.
                        % QNX has no road map. The simulated driver keeps
                        % the car on the road, so the target is limited to
                        % the road width (same margin as the MATLAB planner).
                        maxAbsOffset = max(0, app.Road.RoadHalfWidthM - ...
                            app.Road.VehicleWidthM/2 - 0.20);
                        responsePlan.TargetLaneOffsetM = min(maxAbsOffset, ...
                            max(-maxAbsOffset, ...
                            app.Plant.StateA.LaneOffset + qsp.LatShiftM));
                        responsePlan.TargetDecelMps2 = qsp.DecelMps2;
                        responsePlan.ManeuverLabel = ...
                            string(qsp.Direction) + " (QNX)";
                    end
                end
            else
                if isfield(app.LastPredRes, 'Ready') && app.LastPredRes.Ready
                    if app.LastPredRes.CTRV_Fixed.Warning || ...
                            app.LastPredRes.CTRV_Uncertainty.Warning
                        responseStatus = "HIGH";
                    else
                        responseStatus = "CLEAR";
                    end
                else
                    responseStatus = "STALE";
                end
                responsePlan = app.LastSafetyPlan;
                if ~isstruct(responsePlan) || ~isfield(responsePlan, 'Needed')
                    responsePlan = struct('Available', false, ...
                        'Needed', false, 'ManeuverLabel', "Keep Lane", ...
                        'TargetLaneOffsetM', app.Plant.StateA.LaneOffset, ...
                        'TargetDecelMps2', app.BrakeDecelSpin.Value, ...
                        'IsQNX', false);
                else
                    responsePlan.IsQNX = false;
                end
            end

            app.VirtualResponse.ReactionTimeS = app.BrakeReactionSpin.Value;
            app.VirtualResponse.DecelerationMps2 = app.BrakeDecelSpin.Value;
            if strcmp(app.ResponseModeDrop.Value, 'Follow Safety Path')
                app.VirtualResponse.Mode = "FollowSafetyPath";
            else
                app.VirtualResponse.Mode = "BrakeOnly";
            end

            app.VirtualResponse.step( ...
                app.Plant, responseStatus, app.VirtualBrakeCheck.Value, responsePlan);
        end

        function exportTabScreenshots(app, outDir)
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            tabs = [app.ScenarioTab app.LiveTab app.ModelTab app.ExperimentTab];
            names = {'twin_tab1_scenario.png','twin_tab2_live.png','twin_tab3_model_lab.png','twin_tab4_experiments.png'};
            for i = 1:min(numel(tabs), numel(names))
                app.TabGroup.SelectedTab = tabs(i);
                drawnow;
                exportapp(app.UIFigure, fullfile(outDir, names{i}));
            end
        end

        function refreshUI(app)
            app.refreshLiveTab();
        end

        function runBatch(app)
            app.runBatchSweep();
        end

        function showSelectedRecordedExperiment(app)
            % Public entry point for verification scripts and automation.
            app.showRecordedExperiment();
        end

        function configureScenario(app, roadType, laneCount, vehicleCount)
            % Public scenario configuration entry point for scripts and the UI.
            if nargin>=2 && ~isempty(roadType)
                value=string(roadType);
                if value=="Hairpin", value="Hairpin bend"; elseif value=="CircularArc", value="Circular curve"; elseif value=="Sinusoidal", value="Sinusoidal blind curve"; end
                app.RoadDrop.Value=char(value);
            end
            if nargin>=3 && ~isempty(laneCount), app.LaneCountSpin.Value=laneCount; end
            if nargin>=4 && ~isempty(vehicleCount), app.VehicleCountSpin.Value=vehicleCount; end
            app.onResetClicked();
        end

        function delete(app)
            app.stopPlayback();
            if ~isempty(app.Bridge)
                delete(app.Bridge);
            end
            if ~isempty(app.UIFigure) && isvalid(app.UIFigure)
                delete(app.UIFigure);
            end
        end
    end

    methods (Access = private)
        function buildUI(app, visibleMode)
            app.UIFigure = uifigure( ...
                'Name', 'V2V Digital Twin | Scenario Builder', ...
                'Position', [30 30 1400 760], ...
                'Color', [0.95 0.97 0.98], ...
                'CloseRequestFcn', @(~,~) app.onCloseRequest(), ...
                'Visible', visibleMode);

            root=uigridlayout(app.UIFigure,[3 1]);
            root.RowHeight={78,'1x',34}; root.Padding=[18 14 18 12]; root.RowSpacing=8;
            header=uigridlayout(root,[1 2]); header.ColumnWidth={'1x',160}; header.Padding=[8 3 8 3];
            titleBox=uigridlayout(header,[2 1]); titleBox.RowHeight={34,24}; titleBox.Padding=[0 0 0 0];
            uilabel(titleBox,'Text','Build a driving scenario','FontSize',21,'FontWeight','bold','FontColor',[0.08 0.15 0.21]);
            uilabel(titleBox,'Text','Choose road geometry, traffic, and communication conditions.','FontSize',13,'FontColor',[0.34 0.43 0.51]);
            uilabel(header,'Text','SCENARIO DRAFT','FontSize',11,'FontWeight','bold','HorizontalAlignment','center', ...
                'FontColor',[0.09 0.39 0.53],'BackgroundColor',[0.90 0.95 0.97]);

            app.TabGroup=uitabgroup(root);
            app.ScenarioTab=uitab(app.TabGroup,'Title','Scenario Builder','BackgroundColor',[0.95 0.97 0.98]);
            app.LiveTab=uitab(app.TabGroup,'Title','Live Twin','BackgroundColor',[0.95 0.97 0.98]);
            app.ModelTab=uitab(app.TabGroup,'Title','Model Lab','BackgroundColor',[0.95 0.97 0.98]);
            app.ExperimentTab=uitab(app.TabGroup,'Title','Experiments','BackgroundColor',[0.95 0.97 0.98]);
            app.buildScenarioBuilderTab(app.ScenarioTab);
            app.buildLiveTab(app.LiveTab);
            app.buildComparisonTab(app.ModelTab);
            app.buildBatchTab(app.ExperimentTab);
            app.rebuildOfflineFleet();
            app.refreshScenarioPreview();

            footer=uigridlayout(root,[1 3]); footer.ColumnWidth={'1x','1x','1x'}; footer.Padding=[8 0 8 0];
            uilabel(footer,'Text','MATLAB digital twin  ·  Offline-first scenario design','FontSize',10,'FontColor',[0.39 0.48 0.55]);
            uilabel(footer,'Text','QNX protocol  ·  UDP 5000 / 5001 / 5002','FontSize',10,'FontColor',[0.39 0.48 0.55],'HorizontalAlignment','center');
            uilabel(footer,'Text','Twin currently evaluates the selected A/B pair','FontSize',10,'FontColor',[0.39 0.48 0.55],'HorizontalAlignment','right');
        end

        function buildScenarioBuilderTab(app,tab)
            g=uigridlayout(tab,[1 3]); g.ColumnWidth={255,'1x',255}; g.ColumnSpacing=12; g.Padding=[10 12 10 12];
            left=uipanel(g,'Title','ROAD & TRAFFIC','FontWeight','bold','BackgroundColor',[1 1 1],'ForegroundColor',[0.10 0.25 0.33]);
            lg=uigridlayout(left,[10 1]); lg.RowHeight={22,34,68,72,26,32,26,32,'1x',38}; lg.Padding=[12 10 12 10]; lg.RowSpacing=6;
            uilabel(lg,'Text','Road shape','FontColor',[0.30 0.41 0.49]);
            app.RoadDrop=uidropdown(lg,'Items',{'Sinusoidal blind curve','Circular curve','Hairpin bend'}, ...
                'Value','Sinusoidal blind curve','ValueChangedFcn',@(~,~)app.onRoadTypeChanged());
            pair=uigridlayout(lg,[2 2]); pair.ColumnWidth={'1x','1x'}; pair.RowHeight={24,36}; pair.Padding=[0 0 0 0];
            uilabel(pair,'Text','Lanes','FontColor',[0.30 0.41 0.49]); uilabel(pair,'Text','Vehicles','FontColor',[0.30 0.41 0.49]);
            app.LaneCountSpin=uispinner(pair,'Limits',[2 6],'RoundFractionalValues','on','Value',2,'ValueChangedFcn',@(~,~)app.onResetClicked());
            app.VehicleCountSpin=uispinner(pair,'Limits',[2 12],'RoundFractionalValues','on','Value',2, ...
                'ValueChangedFcn',@(~,~)app.onResetClicked());
            pair2=uigridlayout(lg,[2 2]); pair2.ColumnWidth={'1x','1x'}; pair2.RowHeight={26,36}; pair2.Padding=[0 0 0 0];
            uilabel(pair2,'Text','Lane width (m)','FontColor',[0.30 0.41 0.49]); uilabel(pair2,'Text','Curve radius (m)','FontColor',[0.30 0.41 0.49]);
            app.LaneWidthSpin=uispinner(pair2,'Limits',[2.5 5],'Value',3.6,'Step',0.1,'ValueChangedFcn',@(~,~)app.onResetClicked());
            app.RadiusSpin=uispinner(pair2,'Limits',[8 100],'Value',24,'Step',1,'ValueChangedFcn',@(~,~)app.onResetClicked());
            app.SpeedALabel=uilabel(lg,'Text','Vehicle A speed · 15 m/s','FontColor',[0.30 0.41 0.49]);
            app.SpeedASlider=uislider(lg,'Limits',[2 40],'Value',15,'MajorTicks',[],'ValueChangedFcn',@(~,~)app.onResetClicked());
            app.SpeedBLabel=uilabel(lg,'Text','Vehicle B speed · 12 m/s','FontColor',[0.30 0.41 0.49]);
            app.SpeedBSlider=uislider(lg,'Limits',[2 40],'Value',12,'MajorTicks',[],'ValueChangedFcn',@(~,~)app.onResetClicked());
            uilabel(lg,'Text','Scenario preview updates as controls change.','FontSize',10,'FontColor',[0.48 0.56 0.61],'WordWrap','on');
            uibutton(lg,'Text','Reset scenario','ButtonPushedFcn',@(~,~)app.onResetClicked());

            mid=uipanel(g,'Title','SCENARIO PREVIEW','FontWeight','bold','BackgroundColor',[1 1 1],'ForegroundColor',[0.10 0.25 0.33]);
            mg=uigridlayout(mid,[4 1]); mg.RowHeight={34,'1x',28,46}; mg.Padding=[12 10 12 10]; mg.RowSpacing=6;
            sceneHead=uigridlayout(mg,[1 2]); sceneHead.ColumnWidth={'1x',240}; sceneHead.Padding=[0 0 0 0];
            uilabel(sceneHead,'Text','Blind-curve scenario','FontSize',14,'FontWeight','bold');
            app.ScenarioInfoLbl=uilabel(sceneHead,'Text','2 lanes · 2 vehicles','HorizontalAlignment','right','FontColor',[0.15 0.42 0.54]);
            preview=uipanel(mg,'BackgroundColor',[0.93 0.96 0.97],'BorderType','line');
            previewGrid=uigridlayout(preview,[1 1]); previewGrid.Padding=[6 6 6 6];
            app.ScenarioAxes=uiaxes(previewGrid,'Color',[0.93 0.96 0.97]);
            uilabel(mg,'Text','● Vehicle A    ● Vehicle B    ● Offline fleet vehicles    Dashed route · predicted path    Shaded · blocked visibility', ...
                'FontSize',10,'FontColor',[0.25 0.43 0.50]);
            actions=uigridlayout(mg,[1 2]); actions.ColumnWidth={160,220}; actions.Padding=[0 0 0 0];
            uibutton(actions,'Text','Load saved scenario','ButtonPushedFcn',@(~,~)app.loadScenario());
            uibutton(actions,'Text','Continue to V2V settings','BackgroundColor',[0.08 0.42 0.53],'FontColor',[1 1 1], ...
                'ButtonPushedFcn',@(~,~)app.goToLiveSettings());

            right=uipanel(g,'Title','V2V & EXECUTION','FontWeight','bold','BackgroundColor',[1 1 1],'ForegroundColor',[0.10 0.25 0.33]);
            rg=uigridlayout(right,[16 1]); rg.RowHeight={24,36,24,36,24,36,24,36,20,30,20,30,42,'1x',1,1}; rg.Padding=[12 10 12 10]; rg.RowSpacing=6;
            uilabel(rg,'Text','Artificial delay (ms)','FontColor',[0.30 0.41 0.49]);
            app.DelayASpin=uispinner(rg,'Limits',[0 500],'Value',40,'Step',10,'ValueChangedFcn',@(~,~)app.onConfigChanged()); app.DelayBSpin=app.DelayASpin;
            uilabel(rg,'Text','Packet loss (%)','FontColor',[0.30 0.41 0.49]);
            app.LossSpin=uispinner(rg,'Limits',[0 80],'Value',0,'Step',1,'ValueChangedFcn',@(~,~)app.onConfigChanged());
            uilabel(rg,'Text','Stale timeout (ms)','FontColor',[0.30 0.41 0.49]);
            app.StaleTimeoutSpin=uispinner(rg,'Limits',[100 2000],'Value',500,'Step',50,'ValueChangedFcn',@(~,~)app.onTimeoutChanged());
            uilabel(rg,'Text','Run mode','FontColor',[0.30 0.41 0.49]);
            app.RunModeDrop=uidropdown(rg,'Items',{'Offline simulation','QNX VM sender'},'Value','Offline simulation','ValueChangedFcn',@(~,~)app.onUdpToggle());
            app.QnxIpLabel=uilabel(rg,'Text','QNX VM IP address','FontColor',[0.30 0.41 0.49],'Visible','off');
            app.QnxIpField=uieditfield(rg,'text','Value','192.168.93.131','Visible','off');
            app.QnxPortLabel=uilabel(rg,'Text','QNX input port','FontColor',[0.30 0.41 0.49],'Visible','off');
            app.QnxPortSpin=uispinner(rg,'Limits',[1024 65535],'Value',5000,'Visible','off');
            app.PlayBtn=uibutton(rg,'Text','▶  Run scenario','BackgroundColor',[0.08 0.42 0.53],'FontColor',[1 1 1], ...
                'FontWeight','bold','ButtonPushedFcn',@(~,~)app.onRunScenario());
            app.UdpStatusLbl=uilabel(rg,'Text','QNX warning prediction uses selected A/B pair; extra vehicles run in offline twin mode.', ...
                'FontSize',10,'FontColor',[0.39 0.49 0.55],'WordWrap','on');
            app.LaneOffsetSpin=uispinner(rg,'Limits',[0 10],'Value',0,'Visible','off');
            app.GpsSigmaSpin=uispinner(rg,'Limits',[0 5],'Value',0.5,'Visible','off');
            app.RadiusSpin.Enable='off';
        end

        function buildLiveTab(app, tab)
            g = uigridlayout(tab, [1, 2]);
            g.ColumnWidth = {'1x',235}; g.Padding = [10 10 10 10]; g.ColumnSpacing=10;

            center = uigridlayout(g,[3,1]);
            center.RowHeight={76,'1.4x','0.78x'}; center.Padding=[0 0 0 0]; center.RowSpacing=9;
            kGrid = uigridlayout(center, [1, 6]);
            kGrid.Padding = [0 0 0 0]; kGrid.ColumnSpacing=8;
            [~, app.KpiTrueSepLbl]  = app.makeCard(kGrid, 1, 'CURRENT GAP', '82.4 m', [0.10 0.16 0.28]);
            [~, app.KpiPredMinLbl]  = app.makeCard(kGrid, 2, 'PREDICTED dmin', '0.00 m', [0.08 0.42 0.54]);
            [~, app.KpiCollProbLbl] = app.makeCard(kGrid, 3, 'COLLISION RISK', '0.0%', [0.55 0.25 0.78]);
            [~, app.KpiWarnLbl]     = app.makeCard(kGrid, 4, 'WARNING STATE', 'SAFE', [0.06 0.50 0.28]);
            [~, app.KpiLosLbl]      = app.makeCard(kGrid, 5, 'VISIBILITY', 'CLEAR', [0.78 0.16 0.16]);
            [~, app.KpiUdpLbl]      = app.makeCard(kGrid, 6, 'PACKETS · SIM/UDP', '0 / 0', [0.20 0.28 0.38]);

            mapPanel=uipanel(center,'Title','LIVE ROAD SCENE','FontWeight','bold','BackgroundColor',[1 1 1], ...
                'ForegroundColor',[0.12 0.24 0.31]);
            mapGrid=uigridlayout(mapPanel,[1 1]); mapGrid.Padding=[8 8 8 8];
            app.MapAxes = uiaxes(mapGrid,'Color',[0.985 0.99 0.99]);
            plotGrid=uigridlayout(center,[1,1]); plotGrid.Padding=[0 0 0 0];
            plotPanel=uipanel(plotGrid,'Title','SEPARATION / PREDICTION HISTORY','FontWeight','bold', ...
                'BackgroundColor',[1 1 1],'ForegroundColor',[0.12 0.24 0.31]);
            plotAxesGrid=uigridlayout(plotPanel,[1 1]); plotAxesGrid.Padding=[8 4 8 6];
            app.TimeSeriesAxes=uiaxes(plotAxesGrid,'Color',[0.985 0.99 0.99]);

            status=uipanel(g,'Title','SYSTEM STATUS','FontWeight','bold','BackgroundColor',[1 1 1], ...
                'ForegroundColor',[0.12 0.24 0.31]);
            sg=uigridlayout(status,[21,1]); sg.RowHeight={16,24,16,24,16,24,16,38,16,40,18,22,22,24,28,16,24,16,24,32,28};
            sg.Padding=[12 8 12 8]; sg.RowSpacing=3; sg.Scrollable='on';
            uilabel(sg,'Text','EXECUTION','FontSize',10,'FontWeight','bold','FontColor',[0.43 0.51 0.56]);
            app.SimModeLbl=uilabel(sg,'Text','PAUSED · OFFLINE','FontSize',13,'FontWeight','bold','FontColor',[0.08 0.44 0.31]);
            uilabel(sg,'Text','QNX LINK','FontSize',10,'FontWeight','bold','FontColor',[0.43 0.51 0.56]);
            app.LinkStateLbl=uilabel(sg,'Text','NOT CONNECTED','FontSize',12,'FontWeight','bold','FontColor',[0.65 0.42 0.10]);
            uilabel(sg,'Text','ACTIVE SCENARIO','FontSize',10,'FontWeight','bold','FontColor',[0.43 0.51 0.56]);
            app.ScenarioStateLbl=uilabel(sg,'Text','Sinusoidal · 2 lanes','FontSize',12,'FontColor',[0.15 0.23 0.29]);
            uilabel(sg,'Text','LATEST EVENT','FontSize',10,'FontWeight','bold','FontColor',[0.43 0.51 0.56]);
            app.EventStateLbl=uilabel(sg,'Text','Waiting for simulation','FontSize',11,'FontColor',[0.15 0.23 0.29],'WordWrap','on');
            uilabel(sg,'Text','SAFETY PATH ADVISORY','FontSize',10,'FontWeight','bold','FontColor',[0.00 0.48 0.55]);
            app.SafetyAdvisoryLbl=uilabel(sg,'Text','Keep lane (monitoring)','FontSize',11,'FontWeight','bold','FontColor',[0.08 0.44 0.31],'WordWrap','on');
            uilabel(sg,'Text','VEHICLE PAIR','FontSize',10,'FontWeight','bold','FontColor',[0.43 0.51 0.56]);
            uilabel(sg,'Text','A  →  Vehicle A','FontSize',11,'FontColor',[0.08 0.42 0.54]);
            uilabel(sg,'Text','B  →  Vehicle B','FontSize',11,'FontColor',[0.76 0.31 0.15]);
            app.VirtualBrakeCheck=uicheckbox(sg,'Text','Driver follows advisory on A','Value',false,'FontColor',[0.08 0.42 0.54]);
            app.ResponseModeDrop=uidropdown(sg,'Items',{'Follow Safety Path','Brake Only'},'Value','Follow Safety Path');
            uilabel(sg,'Text','Reaction time (s)','FontSize',10,'FontColor',[0.43 0.51 0.56]);
            app.BrakeReactionSpin=uispinner(sg,'Limits',[0 2],'Step',0.05,'Value',0.25);
            uilabel(sg,'Text','Fallback decel (m/s²)','FontSize',10,'FontColor',[0.43 0.51 0.56]);
            app.BrakeDecelSpin=uispinner(sg,'Limits',[0.1 8],'Step',0.1,'Value',3.0);
            app.LivePauseBtn=uibutton(sg,'Text','▶  Run simulation','BackgroundColor',[0.08 0.42 0.53], ...
                'FontColor',[1 1 1],'ButtonPushedFcn',@(~,~)app.onPlayToggle());
            uibutton(sg,'Text','Export live log (CSV)', ...
                'ButtonPushedFcn',@(~,~)app.onExportLogs());
        end

        function buildComparisonTab(app, tab)
            g = uigridlayout(tab, [3, 1]);
            g.RowHeight = {42, 200, '1x'};
            g.Padding = [10 10 10 10];
            g.RowSpacing = 8;

            topBar = uigridlayout(g, [1, 2]);
            topBar.ColumnWidth = {260, '1x'};
            topBar.Padding = [0 0 0 0];
            uibutton(topBar, 'Text', 'Run 4s Benchmark on Current Settings', ...
                'BackgroundColor', [0.15 0.39 0.92], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) app.runSingleComparison());
            uilabel(topBar, 'Text', 'Compares CV, CTRV (Raw), CTRV X,Y-only age compensation (labelled QNX_Baseline; not the current QNX code), Fixed Age-Comp CTRV (X,Y,Heading; closest to current QNX), and Uncertainty-Aware CTRV against Twin Ground Truth.', ...
                'WordWrap', 'on');

            app.CompTable = uitable(g);

            cGrid = uigridlayout(g, [1, 2]);
            cGrid.Padding = [0 0 0 0];
            app.CompErrAxes = uiaxes(cGrid);
            app.CompAdeAxes = uiaxes(cGrid);
        end

        function buildBatchTab(app, tab)
            g = uigridlayout(tab, [3, 1]);
            g.RowHeight = {42, '1x', '1x'};
            g.Padding = [10 10 10 10];
            g.RowSpacing = 8;

            bar = uigridlayout(g, [1, 5]);
            bar.ColumnWidth = {230, 150, 150, 155, '1x'};
            bar.Padding = [0 0 0 0];
            app.ExperimentDrop=uidropdown(bar,'Items',{'Delay and packet counts','Stale-timeout boundary','20% packet loss', ...
                'Burst blackout and recovery','Head-on collision stages','RTOS timing summary'},'Value','Delay and packet counts');
            uibutton(bar, 'Text', 'Show Recorded Data', ...
                'BackgroundColor', [0.08 0.42 0.54], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) app.showRecordedExperiment());
            uibutton(bar, 'Text', 'Run Parameter Sweep', ...
                'BackgroundColor', [0.06 0.52 0.30], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) app.runBatchSweep());
            uibutton(bar, 'Text', 'Export Current CSV', 'ButtonPushedFcn', @(~,~) app.exportBatchCsv());
            app.BatchStatusLbl = uilabel(bar, 'Text', 'Recorded observations come from the supplied DOCX; parameter sweep rows are newly simulated.');

            app.BatchTable = uitable(g);
            app.BatchAxes  = uiaxes(g);
        end

        function type=selectedRoadType(app)
            switch string(app.RoadDrop.Value)
                case "Hairpin bend", type="Hairpin";
                case "Circular curve", type="CircularArc";
                otherwise, type="Sinusoidal";
            end
        end

        function rebuildOfflineFleet(app)
            if isempty(app.Fleet), app.Fleet=OfflineFleetSimulator(); end
            app.Fleet.configure(app.Road,app.VehicleCountSpin.Value,app.LaneWidthSpin.Value, ...
                app.SpeedASlider.Value,app.SpeedBSlider.Value);
            app.updateFleetStatusText();
        end

        function updateFleetStatusText(app)
            if app.VehicleCountSpin.Value>2
                [gap,id1,id2]=app.Fleet.nearestPair(app.Plant.StateA,app.Plant.StateB);
                app.UdpStatusLbl.Text=sprintf('Offline fleet: %d vehicles · nearest current gap %.1f m (%s / %s). QNX prediction remains on A/B.', ...
                    app.VehicleCountSpin.Value,gap,char(id1),char(id2));
            else
                app.UdpStatusLbl.Text='Two-vehicle A/B scenario selected; offline and QNX pair use the same vehicles.';
            end
        end

        function refreshScenarioPreview(app)
            if isempty(app.ScenarioAxes) || ~isvalid(app.ScenarioAxes), return; end
            ax=app.ScenarioAxes; cla(ax,'reset'); ax.Color=[0.93 0.96 0.97]; hold(ax,'on');
            if app.Road.RoadType=="Hairpin"
                s0=-15; s1=pi*app.Road.CurveRadiusM+15; n=360;
            else
                s0=-55; s1=55; n=260;
            end
            [xc,yc,yL,yR,xL,xR]=app.Road.sampleRoadBoundaries(s0,s1,n);
            fill(ax,[xL fliplr(xR)],[yL fliplr(yR)],[0.90 0.94 0.95],'EdgeColor','none','HandleVisibility','off');
            plot(ax,xc,yc,'--','Color',[0.62 0.70 0.75],'LineWidth',1,'DisplayName','Road centerline');
            plot(ax,xL,yL,'Color',[0.70 0.77 0.81],'LineWidth',1,'HandleVisibility','off');
            plot(ax,xR,yR,'Color',[0.70 0.77 0.81],'LineWidth',1,'HandleVisibility','off');
            for li=1:(app.LaneCountSpin.Value-1)
                off=-app.Road.RoadHalfWidthM+li*(2*app.Road.RoadHalfWidthM/app.LaneCountSpin.Value);
                ss=linspace(s0,s1,180); lx=zeros(size(ss)); ly=lx;
                for j=1:numel(ss), [lx(j),ly(j)]=app.Road.stateAtX(ss(j),0,1,off); end
                plot(ax,lx,ly,':','Color',[0.69 0.76 0.80],'LineWidth',0.8,'HandleVisibility','off');
            end
            fill(ax,app.Road.ObstacleX,app.Road.ObstacleY,[0.40 0.52 0.43],'FaceAlpha',0.58, ...
                'EdgeColor','none','DisplayName','Occluding hillside');
            if ~isempty(app.LastFutureA)
                plot(ax,app.LastFutureA(:,1),app.LastFutureA(:,2),'--','Color',[0.08 0.42 0.54],'LineWidth',1.6,'DisplayName','A predicted route');
                plot(ax,app.LastFutureB(:,1),app.LastFutureB(:,2),'--','Color',[0.85 0.45 0.23],'LineWidth',1.6,'DisplayName','B predicted route');
            end
            a=app.Plant.StateA; b=app.Plant.StateB;
            [xa,ya]=app.Road.getVehicleBoxCorners(a.X,a.Y,a.Heading);
            [xb,yb]=app.Road.getVehicleBoxCorners(b.X,b.Y,b.Heading);
            fill(ax,xa,ya,[0.06 0.42 0.55],'EdgeColor',[0.03 0.28 0.37], ...
                'DisplayName','Vehicle A','Tag','TwinVehicle');
            fill(ax,xb,yb,[0.88 0.45 0.22],'EdgeColor',[0.63 0.28 0.12], ...
                'DisplayName','Vehicle B','Tag','TwinVehicle');
            if app.Road.RoadType=="Hairpin", xlim(ax,[-40 40]); ylim(ax,[-24 82]); else, xlim(ax,[-60 60]); ylim(ax,[-30 30]); end
            xlabel(ax,'X (m)'); ylabel(ax,'Y (m)');
            title(ax,sprintf('TOP-DOWN  ·  %d LANES  ·  %d VEHICLES',app.LaneCountSpin.Value,app.VehicleCountSpin.Value),'FontSize',10,'FontWeight','normal');
            % Keep hold enabled while adding the fleet. With hold off MATLAB
            % replaces the axes children on every fill, leaving only the last car.
            hold(ax,'on');
            if ~isempty(app.Fleet)
                for fi=1:numel(app.Fleet.Extra)
                    st=app.Fleet.Extra(fi); [vx,vy]=app.Road.getVehicleBoxCorners(st.X,st.Y,st.Heading);
                    if fi==1
                        fill(ax,vx,vy,[0.24 0.61 0.67],'EdgeColor',[0.10 0.38 0.43], ...
                            'DisplayName','Offline fleet vehicle','Tag','TwinVehicle');
                    else
                        fill(ax,vx,vy,[0.24 0.61 0.67],'EdgeColor',[0.10 0.38 0.43], ...
                            'HandleVisibility','off','Tag','TwinVehicle');
                    end
                end
            end
            hold(ax,'off'); grid(ax,'on'); axis(ax,'equal');
            [fleetGap,~,~]=app.Fleet.nearestPair(app.Plant.StateA,app.Plant.StateB);
            if isvalid(app.ScenarioInfoLbl)
                app.ScenarioInfoLbl.Text=sprintf('%d lanes · %d vehicles · min gap %.1fm', ...
                    app.LaneCountSpin.Value,app.VehicleCountSpin.Value,fleetGap);
            end
            app.updateFleetStatusText();
        end

        function onConfigChanged(app)
            app.Plant.SpeedA         = app.SpeedASlider.Value;
            app.Plant.SpeedB         = app.SpeedBSlider.Value;
            app.SpeedALabel.Text=sprintf('Vehicle A speed · %.0f m/s',app.SpeedASlider.Value);
            app.SpeedBLabel.Text=sprintf('Vehicle B speed · %.0f m/s',app.SpeedBSlider.Value);
            app.Channel.DelayMeanMsA = app.DelayASpin.Value;
            app.Channel.DelayMeanMsB = app.DelayBSpin.Value;
            app.Channel.PacketLossProbA = app.LossSpin.Value / 100.0;
            app.Channel.PacketLossProbB = app.LossSpin.Value / 100.0;
            app.Channel.GpsSigmaM    = app.GpsSigmaSpin.Value;
            app.Bridge.TargetIP      = string(app.QnxIpField.Value);
            app.Bridge.TargetPort    = app.QnxPortSpin.Value;
        end

        function onUdpToggle(app)

            app.onConfigChanged();
        
            mode = string(app.RunModeDrop.Value);
        
            app.Bridge.Enabled = mode ~= "Offline simulation";
            app.QnxEpochNs = NaN;
            app.SimPace = NaN;
        
            qnxVisible = 'off';
        
            if app.Bridge.Enabled
                qnxVisible = 'on';
            end
        
            app.QnxIpLabel.Visible = qnxVisible;
            app.QnxIpField.Visible = qnxVisible;
            app.QnxPortLabel.Visible = qnxVisible;
            app.QnxPortSpin.Visible = qnxVisible;
        
            if app.Bridge.Enabled
        
                app.Bridge.TargetIP = string(app.QnxIpField.Value);
                app.Bridge.TargetPort = app.QnxPortSpin.Value;
        
                ok = app.Bridge.openSocket();
        
                if ok
                    app.Bridge.sendTimeSyncRequest();
        
                    app.UdpStatusLbl.Text = sprintf( ...
                        'QNX link opened to %s:%d. Waiting for clock synchronization.', ...
                        app.Bridge.TargetIP,app.Bridge.TargetPort);
                else
                    app.UdpStatusLbl.Text = sprintf( ...
                        'UDP Error: %s',app.Bridge.LastError);
                end
        
            else
        
                app.Bridge.closeSocket();
        
                app.UdpStatusLbl.Text = ...
                    'Offline simulation selected. No UDP packets are sent.';
        
            end
        
            if isvalid(app.UIFigure)
                app.refreshScenarioPreview();
                app.refreshLiveTab();
            end
        end
        function onRoadTypeChanged(app)
            if strcmp(app.RoadDrop.Value,'Hairpin bend')
                app.RadiusSpin.Value=24; app.RadiusSpin.Enable='on';
            elseif strcmp(app.RoadDrop.Value,'Circular curve')
                app.RadiusSpin.Value=60; app.RadiusSpin.Enable='on';
            else
                app.RadiusSpin.Enable='off';
            end
            app.onResetClicked();
        end

        function onTimeoutChanged(app)
            app.Predictor.MessageTimeoutS=app.StaleTimeoutSpin.Value/1000;
            app.onConfigChanged();
        end

        function goToLiveSettings(app)
            app.onConfigChanged(); app.TabGroup.SelectedTab=app.LiveTab;
        end

        function onRunScenario(app)
            app.onResetClicked();
            app.TabGroup.SelectedTab=app.LiveTab;
            app.onPlayToggle();
        end

        function loadScenario(app)
            [f,p]=uigetfile('*.mat','Load scenario',fullfile(char(app.ProjectRoot),'scenarios'));
            if isequal(f,0), return; end
            payload=load(fullfile(p,f));
            if ~isfield(payload,'ScenarioConfig')
                uialert(app.UIFigure,'MAT-file must contain a ScenarioConfig struct.','Scenario not loaded'); return;
            end
            c=payload.ScenarioConfig;
            if isfield(c,'RoadType'), app.configureScenario(c.RoadType,[]); end
            if isfield(c,'LaneCount'), app.LaneCountSpin.Value=c.LaneCount; end
            if isfield(c,'LaneWidthM'), app.LaneWidthSpin.Value=c.LaneWidthM; end
            if isfield(c,'RadiusM'), app.RadiusSpin.Value=c.RadiusM; end
            if isfield(c,'SpeedA'), app.SpeedASlider.Value=c.SpeedA; end
            if isfield(c,'SpeedB'), app.SpeedBSlider.Value=c.SpeedB; end
            if isfield(c,'DelayMs'), app.DelayASpin.Value=c.DelayMs; end
            if isfield(c,'PacketLossPct'), app.LossSpin.Value=c.PacketLossPct; end
            app.onResetClicked();
        end

        function onPlayToggle(app)
            if app.IsPlaying
                app.stopPlayback();
            else
                app.IsPlaying = true;
                app.PlayBtn.Text = 'Ⅱ  Pause scenario';
                app.PlayBtn.BackgroundColor = [0.72 0.27 0.20];
                app.LivePauseBtn.Text = 'Ⅱ  Pause simulation';
                app.LivePauseBtn.BackgroundColor = [0.72 0.27 0.20];
                % QNX mode: short period; each tick simulates the wall-clock
                % time that has actually passed (see onTimerTick).
                % Offline mode: unchanged (80 ms, four 20 ms substeps).
                app.LastTickTic = tic;
                app.SubstepRemainderS = 0;
                app.PaceWindowTic = tic;
                app.PaceWindowSimS = app.Plant.SimTimeS;
                app.LastRenderTic = uint64(0);
                if app.Bridge.Enabled
                    tickPeriod = 0.04;
                else
                    tickPeriod = 0.08;
                end
                app.LiveTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', tickPeriod, ...
                    'TimerFcn', @(~,~) app.onTimerTick());
                start(app.LiveTimer);
            end
        end

        function stopPlayback(app)
            app.IsPlaying = false;
            if ~isempty(app.PlayBtn) && isvalid(app.PlayBtn)
                app.PlayBtn.Text = '▶  Run scenario'; app.PlayBtn.BackgroundColor = [0.08 0.42 0.53];
            end
            if ~isempty(app.LivePauseBtn) && isvalid(app.LivePauseBtn)
                app.LivePauseBtn.Text='▶  Run simulation'; app.LivePauseBtn.BackgroundColor=[0.08 0.42 0.53];
            end
            if ~isempty(app.LiveTimer) && isvalid(app.LiveTimer)
                stop(app.LiveTimer);
                delete(app.LiveTimer);
            end
            app.LiveTimer = timer.empty;
        end

        function onTimerTick(app)
            if ~isvalid(app.UIFigure)
                app.stopPlayback();
                return;
            end
            if app.Road.RoadType=="Hairpin"
                finished=app.Plant.StateA.XQuery < -20 || app.Plant.StateB.XQuery > pi*app.Road.CurveRadiusM+20;
            else
                finished=app.Plant.StateA.X < -45 || app.Plant.StateB.X > 45;
            end
            if finished
                app.stopPlayback();
                return;
            end
            if app.Bridge.Enabled
                % QNX mode: keep simulation time locked to the wall clock,
                % because QNX measures ages and predicts in real seconds.
                dt = app.Plant.TimeStepS;
                if app.LastTickTic == 0
                    app.LastTickTic = tic;
                end
                elapsedS = toc(app.LastTickTic);
                app.LastTickTic = tic;
                budgetS = app.SubstepRemainderS + elapsedS;
                nSteps = floor(budgetS / dt + 1e-9);
                maxSteps = 25;   % at most 0.5 s of simulation per tick
                if nSteps > maxSteps
                    % MATLAB stalled: drop the backlog. The simulation falls
                    % behind the wall clock; anchorQnxEpoch re-anchors the
                    % timestamps so QNX does not see very old packets.
                    nSteps = maxSteps;
                    app.SubstepRemainderS = 0;
                else
                    app.SubstepRemainderS = budgetS - nSteps * dt;
                end
                if nSteps > 0
                    app.stepSimulation(nSteps);
                end
                app.updateSimPace();
                % Redraw at most every 0.15 s; the simulation and the QNX
                % link keep running between redraws.
                if app.LastRenderTic == 0 || toc(app.LastRenderTic) >= 0.15
                    app.refreshLiveTab();
                    if app.TabGroup.SelectedTab == app.ScenarioTab
                        app.refreshScenarioPreview();
                    end
                    app.LastRenderTic = tic;
                end
            else
                app.stepSimulation(4);
                app.refreshLiveTab();
                if app.TabGroup.SelectedTab == app.ScenarioTab
                    app.refreshScenarioPreview();
                end
            end
        end

        function updateSimPace(app)
            % Simulated seconds per wall-clock second over ~1 s windows.
            % Should read about 1.00x in QNX mode.
            if app.PaceWindowTic == 0
                app.PaceWindowTic = tic;
                app.PaceWindowSimS = app.Plant.SimTimeS;
                return;
            end
            wallS = toc(app.PaceWindowTic);
            if wallS >= 1.0
                app.SimPace = (app.Plant.SimTimeS - app.PaceWindowSimS) / wallS;
                app.PaceWindowTic = tic;
                app.PaceWindowSimS = app.Plant.SimTimeS;
            end
        end

        function onStepClicked(app)
            app.onConfigChanged();
            app.stepSimulation(5);
            app.refreshLiveTab();
        end

        function onResetClicked(app)
            app.stopPlayback();
            roadType=app.selectedRoadType(); radius=app.RadiusSpin.Value;
            app.Road = CurvedRoadModel(roadType, 10.0, 25.0, radius);
            app.Road.RoadHalfWidthM=app.LaneWidthSpin.Value*app.LaneCountSpin.Value/2;
            cfg = struct('SpeedA', app.SpeedASlider.Value, 'SpeedB', app.SpeedBSlider.Value, ...
                'LaneOffsetB', app.LaneOffsetSpin.Value);
            app.Plant     = VehicleTwinPlant(app.Road, cfg);
            app.rebuildOfflineFleet();
            app.Channel.reset();
            app.Predictor.reset();
            app.VirtualResponse.reset();
            app.onConfigChanged();
            app.LiveLogs = table();
            app.LastSafetyPlan = struct('Available', false, 'Needed', false, 'ManeuverLabel', "Keep Lane");
            app.QnxEpochNs = NaN;   % simulation time restarts at 0
            app.SimPace = NaN;
            app.stepSimulation(10);
            app.refreshLiveTab();
            app.refreshScenarioPreview();
        end

        function onExportLogs(app)
            logDir = fullfile(char(app.ProjectRoot), 'logs');
            if ~isfolder(logDir)
                mkdir(logDir);
            end
            if isempty(app.LiveLogs)
                app.UdpStatusLbl.Text = 'No live log rows yet; run a scenario first.';
                return;
            end
            if app.Bridge.Enabled, modeTag = 'qnx'; else, modeTag = 'offline'; end
            fileName = sprintf('twin_live_log_%s_%s.csv', modeTag, ...
                char(datetime('now','Format','yyyyMMdd_HHmmss')));
            writetable(app.LiveLogs, fullfile(logDir, fileName));
            app.UdpStatusLbl.Text = sprintf('Saved %d rows to logs/%s', ...
                height(app.LiveLogs), fileName);
        end

        function refreshLiveTab(app)
            stA = app.Plant.StateA;
            stB = app.Plant.StateB;
            currSep = app.Plant.currentSeparation();
            losBlk  = app.Plant.isCurrentLOSBlocked();

            app.KpiTrueSepLbl.Text = sprintf('%.2f m', currSep);
            if losBlk
                app.KpiLosLbl.Text = 'BLIND (Blocked)';
                app.KpiLosLbl.FontColor = [0.78 0.16 0.16];
            else
                app.KpiLosLbl.Text = 'CLEAR (Visible)';
                app.KpiLosLbl.FontColor = [0.06 0.50 0.28];
            end

            res = app.LastPredRes;
            staleS = app.StaleTimeoutSpin.Value / 1000;
            if app.Bridge.Enabled
                % QNX mode: the cards show QNX's decision, not MATLAB's.
                qs = app.Bridge.warningSnapshot(staleS);
                switch qs.Status
                    case "HIGH"
                        app.KpiPredMinLbl.Text = sprintf('%.2f m (@%.2fs)', qs.MinDistanceM, qs.TtcS);
                        app.KpiWarnLbl.Text = 'QNX: HIGH';
                        app.KpiWarnLbl.FontColor = [0.80 0.12 0.12];
                    case "CLEAR"
                        app.KpiPredMinLbl.Text = sprintf('%.2f m (@%.2fs)', qs.MinDistanceM, qs.TtcS);
                        app.KpiWarnLbl.Text = 'QNX: CLEAR';
                        app.KpiWarnLbl.FontColor = [0.06 0.50 0.28];
                    case "STALE"
                        app.KpiPredMinLbl.Text = 'QNX: stale';
                        app.KpiWarnLbl.Text = 'QNX: STALE';
                        app.KpiWarnLbl.FontColor = [0.65 0.42 0.10];
                    otherwise
                        app.KpiPredMinLbl.Text = 'Waiting for QNX...';
                        app.KpiWarnLbl.Text = 'QNX: WAITING';
                        app.KpiWarnLbl.FontColor = [0.43 0.51 0.56];
                end
                if isfinite(qs.AgeAS) && isfinite(qs.AgeBS)
                    app.KpiCollProbLbl.Text = sprintf('n/a · age %.0f/%.0f ms', ...
                        1000*qs.AgeAS, 1000*qs.AgeBS);
                else
                    app.KpiCollProbLbl.Text = 'n/a (QNX)';
                end
            elseif res.Ready
                app.KpiPredMinLbl.Text  = sprintf('%.2f m (@%.2fs)', res.CTRV_Fixed.MinSepM, res.CTRV_Fixed.TClosestS);
                app.KpiCollProbLbl.Text = sprintf('%.1f%%', 100.0 * res.CTRV_Uncertainty.MaxCollisionProb);
                if res.CTRV_Fixed.Warning
                    app.KpiWarnLbl.Text = 'COLLISION WARN!';
                    app.KpiWarnLbl.FontColor = [0.80 0.12 0.12];
                elseif res.CTRV_Uncertainty.Warning
                    app.KpiWarnLbl.Text = 'UNCERT. WARN';
                    app.KpiWarnLbl.FontColor = [0.82 0.45 0.05];
                else
                    app.KpiWarnLbl.Text = 'SAFE';
                    app.KpiWarnLbl.FontColor = [0.06 0.50 0.28];
                end
            else
                app.KpiPredMinLbl.Text  = 'Waiting BSM...';
                app.KpiCollProbLbl.Text = '-';
                app.KpiWarnLbl.Text     = 'INIT';
            end

            totSim = app.Channel.PacketsDeliveredA + app.Channel.PacketsDeliveredB;
            app.KpiUdpLbl.Text = sprintf('%d / %d', totSim, app.Bridge.PacketsTransmitted);
            if app.Bridge.Enabled
                if app.IsPlaying, app.SimModeLbl.Text='RUNNING · QNX LINK'; else, app.SimModeLbl.Text='PAUSED · QNX LINK'; end
            else
                if app.IsPlaying, app.SimModeLbl.Text='RUNNING · OFFLINE SIM'; else, app.SimModeLbl.Text='PAUSED · OFFLINE SIM'; end
            end
            app.ScenarioStateLbl.Text=sprintf('%s · %d lanes · %d vehicles',char(app.Road.RoadType),app.LaneCountSpin.Value,app.VehicleCountSpin.Value);
            if app.Bridge.Enabled
                if app.Bridge.ClockSynced
                    app.LinkStateLbl.Text=sprintf('QNX LINK · TX %d · WARN %d · DIAG %d', ...
                        app.Bridge.PacketsTransmitted,app.Bridge.WarningsReceived,app.Bridge.DiagnosticsReceived);
                    app.LinkStateLbl.FontColor=[0.06 0.50 0.28];
                else
                    app.LinkStateLbl.Text='QNX LINK · WAITING FOR CLOCK SYNC';
                    app.LinkStateLbl.FontColor=[0.65 0.42 0.10];
                end
            else
                app.LinkStateLbl.Text='OFFLINE · NO QNX STREAM';
                app.LinkStateLbl.FontColor=[0.43 0.51 0.56];
            end
            if res.Ready && res.CTRV_Fixed.Warning
                matlabEvent='MATLAB: COLLISION WARNING'; matlabColor=[0.72 0.19 0.16];
            elseif res.Ready && res.CTRV_Uncertainty.Warning
                matlabEvent='MATLAB: UNCERTAINTY PRE-WARN'; matlabColor=[0.65 0.42 0.10];
            elseif res.Ready
                matlabEvent='MATLAB: SAFE'; matlabColor=[0.08 0.44 0.31];
            else
                matlabEvent='MATLAB: waiting for paired messages'; matlabColor=[0.43 0.51 0.56];
            end
            % QNX status display only. Communication and controller updates
            % are performed in stepSimulation(), never in this renderer.
            qnxEvent = 'QNX: offline';
            if app.Bridge.Enabled
                if app.Bridge.LastWarning.Valid
                    warningAgeS = double( ...
                        app.Bridge.localMonotonicNowNs() - ...
                        app.Bridge.LastWarning.ReceivedAtNs) / 1e9;
                    if warningAgeS >= 0 && ...
                            warningAgeS <= app.StaleTimeoutSpin.Value / 1000
                        qnxEvent = ['QNX: ' char(app.Bridge.LastWarning.Status)];
                    else
                        qnxEvent = 'QNX: STALE';
                    end
                else
                    qnxEvent = 'QNX: waiting for warning';
                end
            end
            if app.Bridge.Enabled
                % QNX's verdict leads and sets the colour; MATLAB's own
                % prediction is shown only as a labelled reference.
                switch string(qnxEvent)
                    case "QNX: HIGH",  qnxColor = [0.72 0.19 0.16];
                    case "QNX: CLEAR", qnxColor = [0.08 0.44 0.31];
                    otherwise,         qnxColor = [0.65 0.42 0.10];
                end
                app.EventStateLbl.Text = sprintf('%s   |   reference %s', qnxEvent, matlabEvent);
                app.EventStateLbl.FontColor = qnxColor;
            else
                app.EventStateLbl.Text = sprintf('%s   |   %s', matlabEvent, qnxEvent);
                app.EventStateLbl.FontColor = matlabColor;
            end

            if app.Bridge.Enabled
                qsp = app.Bridge.LastSafetyPath;
                qspFresh = false;
                if qsp.Valid
                    qspAgeS = double(app.Bridge.localMonotonicNowNs() - ...
                        qsp.ReceivedAtNs) / 1e9;
                    qspFresh = qspAgeS >= 0 && ...
                        qspAgeS <= app.StaleTimeoutSpin.Value / 1000;
                end
                if qspFresh
                    app.SafetyAdvisoryLbl.Text = sprintf( ...
                        'QNX: %s %.1fm, decel %.1f (%.2fm)', ...
                        char(qsp.Direction), qsp.LatShiftM, ...
                        qsp.DecelMps2, qsp.SafeMinDistanceM);
                    app.SafetyAdvisoryLbl.FontColor = [0.00 0.48 0.58];
                elseif app.Bridge.LastWarning.Valid && ...
                        string(app.Bridge.LastWarning.Status) == "HIGH"
                    app.SafetyAdvisoryLbl.Text = ...
                        'QNX: HIGH warning; waiting for a fresh safety path';
                    app.SafetyAdvisoryLbl.FontColor = [0.78 0.16 0.16];
                else
                    app.SafetyAdvisoryLbl.Text = 'QNX: no fresh safety-path advisory';
                    app.SafetyAdvisoryLbl.FontColor = [0.43 0.51 0.56];
                end
            else
                sp = app.LastSafetyPlan;
                if ~isempty(sp) && isfield(sp, 'Needed') && sp.Needed
                    app.SafetyAdvisoryLbl.Text = sprintf( ...
                        '%s (Clear %.2fm)', char(sp.ManeuverLabel), ...
                        sp.PredictedSafeMinSepM);
                    if sp.Available
                        app.SafetyAdvisoryLbl.FontColor = [0.00 0.48 0.58];
                    else
                        app.SafetyAdvisoryLbl.FontColor = [0.78 0.16 0.16];
                    end
                else
                    app.SafetyAdvisoryLbl.Text = 'Keep lane (no collision risk)';
                    app.SafetyAdvisoryLbl.FontColor = [0.08 0.44 0.31];
                end
            end

            % Draw 2D Blind-Curve Map
            ax = app.MapAxes;
            cla(ax,'reset');
            hold(ax, 'on');

            if app.Road.RoadType=="Hairpin"
                s0=-15; s1=pi*app.Road.CurveRadiusM+15; nRoad=400;
            else
                s0=-55; s1=55; nRoad=250;
            end
            [xc, yc, yL, yR, xL, xR] = app.Road.sampleRoadBoundaries(s0, s1, nRoad);
            fill(ax, [xL, fliplr(xR)], [yL, fliplr(yR)], [0.90 0.92 0.95], 'EdgeColor', 'none', 'HandleVisibility', 'off');
            plot(ax, xc, yc, '--', 'Color', [0.55 0.60 0.68], 'LineWidth', 1.1, 'DisplayName', 'Road Centerline');
            plot(ax, xL, yL, 'Color', [0.35 0.40 0.48], 'LineWidth', 1.0, 'HandleVisibility', 'off');
            plot(ax, xR, yR, 'Color', [0.35 0.40 0.48], 'LineWidth', 1.0, 'HandleVisibility', 'off');
            for laneIdx=1:(app.LaneCountSpin.Value-1)
                off=-app.Road.RoadHalfWidthM+laneIdx*(2*app.Road.RoadHalfWidthM/app.LaneCountSpin.Value);
                % Draw each divider directly from the road's offset centerline.
                ss=linspace(s0,s1,180); lx=zeros(size(ss)); ly=lx;
                for qi=1:numel(ss), [lx(qi),ly(qi)]=app.Road.stateAtX(ss(qi),0,1,off); end
                plot(ax,lx,ly,':','Color',[0.70 0.73 0.78],'LineWidth',0.9,'HandleVisibility','off');
            end

            % Blind obstacle
            fill(ax, app.Road.ObstacleX, app.Road.ObstacleY, [0.45 0.52 0.42], ...
                'FaceAlpha', 0.65, 'EdgeColor', [0.25 0.30 0.22], 'DisplayName', 'Blind Curve Obstacle');

            % LOS Ray
            if losBlk
                plot(ax, [stA.X, stB.X], [stA.Y, stB.Y], ':', 'Color', [0.85 0.15 0.15], 'LineWidth', 1.4, 'DisplayName', 'LOS Blocked');
            else
                plot(ax, [stA.X, stB.X], [stA.Y, stB.Y], '-', 'Color', [0.10 0.65 0.35], 'LineWidth', 1.2, 'DisplayName', 'LOS Clear');
            end

            % Ground-truth 5s rollout
            if ~isempty(app.LastFutureA)
                plot(ax, app.LastFutureA(:,1), app.LastFutureA(:,2), '-', 'Color', [0.06 0.60 0.30], 'LineWidth', 1.8, 'DisplayName', 'Ground Truth (5s)');
                plot(ax, app.LastFutureB(:,1), app.LastFutureB(:,2), '-', 'Color', [0.06 0.60 0.30], 'LineWidth', 1.8, 'HandleVisibility', 'off');
            end

            if app.Bridge.Enabled
                % QNX mode: draw QNX's own CTRV prediction (1, 2, 5 s
                % points from CTRV_PRED). MATLAB's predictions and MATLAB's
                % offline safety plan are not drawn, so everything shown
                % as a prediction or advisory comes from QNX.
                [qA, qB] = app.Bridge.qnxPredictedPath(staleS);
                if ~isempty(qA)
                    plot(ax, [stA.X; qA(:,1)], [stA.Y; qA(:,2)], '-o', 'Color', [0.12 0.38 0.92], ...
                        'LineWidth', 2.0, 'MarkerSize', 5, 'MarkerFaceColor', [0.12 0.38 0.92], ...
                        'DisplayName', 'QNX CTRV prediction (1/2/5 s)');
                    plot(ax, [stB.X; qB(:,1)], [stB.Y; qB(:,2)], '-o', 'Color', [0.12 0.38 0.92], ...
                        'LineWidth', 2.0, 'MarkerSize', 5, 'MarkerFaceColor', [0.12 0.38 0.92], ...
                        'HandleVisibility', 'off');
                end

                % QNX safety-path advisory, if QNX sends one. The packet
                % holds only direction, lateral shift and deceleration, so
                % MATLAB renders it along the road for display.
                % Once the simulated driver has latched an advisory, draw
                % that target so the line matches what the car is doing;
                % QNX keeps re-planning from the car's new position.
                qsp = app.Bridge.LastSafetyPath;
                latched = app.VirtualResponse.LatchedTargetOffsetM;
                if ~isnan(latched) && app.VirtualResponse.Active
                    tVec = (0:0.05:5.0)';
                    advisoryXY = SafetyPathPlanner.rolloutCandidate( ...
                        app.Road, stA, tVec, 0, latched, 1.0, ...
                        app.VirtualResponse.LatchedDecelMps2);
                    plot(ax, advisoryXY(:,1), advisoryXY(:,2), '-', ...
                        'Color', [0.00 0.72 0.78], 'LineWidth', 3.0, ...
                        'DisplayName', 'QNX advisory being followed');
                elseif qsp.Valid && double(app.Bridge.localMonotonicNowNs() - ...
                        qsp.ReceivedAtNs) / 1e9 <= staleS
                    maxAbsOffset = max(0, app.Road.RoadHalfWidthM - ...
                        app.Road.VehicleWidthM/2 - 0.20);
                    tVec = (0:0.05:5.0)';
                    advisoryXY = SafetyPathPlanner.rolloutCandidate( ...
                        app.Road, stA, tVec, app.BrakeReactionSpin.Value, ...
                        min(maxAbsOffset, max(-maxAbsOffset, stA.LaneOffset + qsp.LatShiftM)), ...
                        1.8, qsp.DecelMps2);
                    plot(ax, advisoryXY(:,1), advisoryXY(:,2), '-', ...
                        'Color', [0.00 0.72 0.78], 'LineWidth', 3.0, ...
                        'DisplayName', 'QNX safety advisory (rendered)');
                end
            else
                % Offline mode: MATLAB predictions and MATLAB safety plan.
                if res.Ready
                    plot(ax, res.CV.TrajA(:,1), res.CV.TrajA(:,2), '--', 'Color', [0.50 0.52 0.58], 'LineWidth', 1.5, 'DisplayName', 'CV (Straight)');
                    plot(ax, res.CV.TrajB(:,1), res.CV.TrajB(:,2), '--', 'Color', [0.50 0.52 0.58], 'LineWidth', 1.5, 'HandleVisibility', 'off');
                    plot(ax, res.CTRV_Fixed.TrajA(:,1), res.CTRV_Fixed.TrajA(:,2), '-', 'Color', [0.12 0.38 0.92], 'LineWidth', 2.0, 'DisplayName', 'CTRV Age-Comp');
                    plot(ax, res.CTRV_Fixed.TrajB(:,1), res.CTRV_Fixed.TrajB(:,2), '-', 'Color', [0.12 0.38 0.92], 'LineWidth', 2.0, 'HandleVisibility', 'off');
                end

                % Suggested Advisory Safety Path for Vehicle A
                if ~isempty(app.LastSafetyPlan) && isfield(app.LastSafetyPlan, 'Needed') && ...
                        app.LastSafetyPlan.Needed && ~isempty(app.LastSafetyPlan.PathXY)
                    plot(ax, app.LastSafetyPlan.PathXY(:,1), app.LastSafetyPlan.PathXY(:,2), '-', ...
                        'Color', [0.00 0.72 0.78], 'LineWidth', 3.0, 'DisplayName', 'Suggested Safety Path');
                end
            end

            % Vehicle Oriented Bounding Boxes
            [axBox, ayBox] = app.Road.getVehicleBoxCorners(stA.X, stA.Y, stA.Heading);
            [bxBox, byBox] = app.Road.getVehicleBoxCorners(stB.X, stB.Y, stB.Heading);
            fill(ax, axBox, ayBox, [0.15 0.42 0.95], 'EdgeColor', [0.05 0.18 0.50], 'DisplayName', 'Vehicle A');
            fill(ax, bxBox, byBox, [0.92 0.32 0.15], 'EdgeColor', [0.55 0.10 0.05], 'DisplayName', 'Vehicle B');
            for fi=1:numel(app.Fleet.Extra)
                st=app.Fleet.Extra(fi); [vx,vy]=app.Road.getVehicleBoxCorners(st.X,st.Y,st.Heading);
                if fi==1
                    fill(ax,vx,vy,[0.24 0.61 0.67],'EdgeColor',[0.10 0.38 0.43],'DisplayName','Offline fleet vehicle');
                else
                    fill(ax,vx,vy,[0.24 0.61 0.67],'EdgeColor',[0.10 0.38 0.43],'HandleVisibility','off');
                end
            end

            hold(ax, 'off');
            grid(ax, 'on');
            axis(ax, 'equal');
            if app.Road.RoadType=="Hairpin"
                xlim(ax,[-40 40]); ylim(ax,[-25 85]);
            else
                xlim(ax, [-55 55]); ylim(ax, [-22 22]);
            end
            if app.Bridge.Enabled
                title(ax, sprintf('Blind Curved-Road Digital Twin · QNX decisions (t = %.2f s)', app.Plant.SimTimeS));
            else
                title(ax, sprintf('Blind Curved-Road Digital Twin · offline MATLAB (t = %.2f s)', app.Plant.SimTimeS));
            end
            xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)');
            legend(ax, 'Location', 'northeastoutside');

            % Time-series chart
            ax2 = app.TimeSeriesAxes;
            cla(ax2,'reset');
            if ~isempty(app.LiveLogs)
                hold(ax2, 'on');
                plot(ax2, app.LiveLogs.TimeS, app.LiveLogs.TrueMinSepM, 'Color', [0.06 0.60 0.30], 'LineWidth', 2.0, 'DisplayName', 'True Min Sep');
                if app.Bridge.Enabled
                    % QNX mode: QNX's predicted minimum separation; gaps
                    % appear where QNX was STALE or not yet reporting.
                    plot(ax2, app.LiveLogs.TimeS, app.LiveLogs.QnxMinSepM, 'Color', [0.12 0.38 0.92], 'LineWidth', 1.8, 'DisplayName', 'QNX CTRV Pred');
                else
                    plot(ax2, app.LiveLogs.TimeS, app.LiveLogs.CTRV_Fixed_MinSepM, 'Color', [0.12 0.38 0.92], 'LineWidth', 1.8, 'DisplayName', 'CTRV Fixed Pred');
                    plot(ax2, app.LiveLogs.TimeS, app.LiveLogs.CV_MinSepM, '--', 'Color', [0.50 0.52 0.58], 'LineWidth', 1.5, 'DisplayName', 'CV Pred');
                end
                yline(ax2, 4.0, ':', 'Color', [0.85 0.15 0.15], 'LineWidth', 1.5, 'DisplayName', '4m Threshold');
                hold(ax2, 'off');
                grid(ax2, 'on');
                title(ax2, 'Predicted vs. True Minimum Separation Over Time');
                xlabel(ax2, 'Simulation Time (s)'); ylabel(ax2, 'Min Separation (m)');
                legend(ax2, 'Location', 'northeast');
            end
        end

        function runSingleComparison(app)
            cfg = struct( ...
                'RoadType', app.selectedRoadType(), ...
                'SpeedA', app.SpeedASlider.Value, ...
                'SpeedB', app.SpeedBSlider.Value, ...
                'LaneOffsetB', app.LaneOffsetSpin.Value, ...
                'DelayMeanMsA', app.DelayASpin.Value, ...
                'DelayMeanMsB', app.DelayBSpin.Value, ...
                'PacketLossProbA', app.LossSpin.Value / 100.0, ...
                'PacketLossProbB', app.LossSpin.Value / 100.0, ...
                'GpsSigmaM', app.GpsSigmaSpin.Value);
            out = DigitalTwinEvaluator.runSingleScenario(cfg, 3.5);
            S = out.Summary;
            app.CompTable.Data = app.roundFloatCols(S);

            cla(app.CompErrAxes);
            bar(app.CompErrAxes, categorical(S.ModelName), S.MeanSepErrM, 'FaceColor', [0.15 0.42 0.92]);
            grid(app.CompErrAxes, 'on');
            title(app.CompErrAxes, 'Mean Minimum Separation Error (m)');
            ylabel(app.CompErrAxes, 'Error (m)');

            cla(app.CompAdeAxes);
            bar(app.CompAdeAxes, categorical(S.ModelName), S.MeanADE_M, 'FaceColor', [0.06 0.58 0.34]);
            grid(app.CompAdeAxes, 'on');
            title(app.CompAdeAxes, '5-Second Trajectory Average Displacement Error (m)');
            ylabel(app.CompAdeAxes, 'ADE (m)');
        end

        function runBatchSweep(app)
            cfg = struct('RoadType', app.selectedRoadType(), ...
                'SpeedA', app.SpeedASlider.Value, 'SpeedB', app.SpeedBSlider.Value);
            bt = DigitalTwinEvaluator.runBatchSweep(cfg);
            app.BatchTable.Data = app.roundFloatCols(bt);
            app.BatchStatusLbl.Text = sprintf('Completed %d model-scenario rows (18 scenarios x 5 models).', height(bt));

            % Aggregate accuracy & false positive rate per model across all 18 scenarios
            models = unique(bt.ModelName, 'stable');
            acc = zeros(numel(models), 1);
            fpr = zeros(numel(models), 1);
            for i = 1:numel(models)
                m = (bt.ModelName == models(i));
                acc(i) = mean(bt.AccuracyPct(m), 'omitnan');
                safeMask = m & (bt.Scenario == "Safe_AdjacentLane");
                fpr(i) = mean(bt.FalsePosPct(safeMask), 'omitnan');
            end
            cla(app.BatchAxes);
            bar(app.BatchAxes, categorical(models), [acc, fpr]);
            grid(app.BatchAxes, 'on');
            title(app.BatchAxes, 'Sweep Aggregate: Detection Accuracy (%) vs. Safe-Lane False Positive Rate (%)');
            ylabel(app.BatchAxes, 'Percentage (%)');
            legend(app.BatchAxes, {'Detection Accuracy (%)', 'False Positive Rate (%)'}, 'Location', 'northeast');
        end

        function exportBatchCsv(app)
            if isempty(app.BatchTable.Data)
                app.runBatchSweep();
            end
            if ~isfolder(fullfile(char(app.ProjectRoot),'logs')), mkdir(fullfile(char(app.ProjectRoot),'logs')); end
            outPath = fullfile(char(app.ProjectRoot), 'logs', 'experiment_results.csv');
            writetable(app.BatchTable.Data, outPath);
            app.BatchStatusLbl.Text = sprintf('Saved %d rows to logs/experiment_results.csv',height(app.BatchTable.Data));
        end

        function showRecordedExperiment(app)
            [T,titleText]=DigitalTwinEvaluator.recordedExperiment(app.ExperimentDrop.Value);
            app.BatchTable.Data=T;
            app.BatchStatusLbl.Text=char(T.Properties.Description);
            cla(app.BatchAxes);
            if ismember('ArtificialDelayMs',T.Properties.VariableNames) && ismember('AgeA_s',T.Properties.VariableNames)
                plot(app.BatchAxes,T.ArtificialDelayMs,T.AgeA_s,'-o','LineWidth',1.8,'DisplayName','Vehicle A age'); hold(app.BatchAxes,'on');
                plot(app.BatchAxes,T.ArtificialDelayMs,T.AgeB_s,'-s','LineWidth',1.8,'DisplayName','Vehicle B age'); hold(app.BatchAxes,'off');
                grid(app.BatchAxes,'on'); xlabel(app.BatchAxes,'Artificial delay (ms)'); ylabel(app.BatchAxes,'Message age (s)');
                legend(app.BatchAxes,'Location','northwest');
            elseif ismember('MinSeparationM',T.Properties.VariableNames)
                plot(app.BatchAxes,1:height(T),T.MinSeparationM,'-o','LineWidth',1.8);
                grid(app.BatchAxes,'on'); ylabel(app.BatchAxes,'Minimum separation (m)');
                xticks(app.BatchAxes,1:height(T)); xticklabels(app.BatchAxes,T.Stage); xtickangle(app.BatchAxes,15);
            else
                numericVars=varfun(@isnumeric,T,'OutputFormat','uniform');
                if any(numericVars)
                names=T.Properties.VariableNames(numericVars); y=T.(names{end});
                if height(T)==1, bar(app.BatchAxes,1,y); else, plot(app.BatchAxes,1:height(T),y,'-o','LineWidth',1.8); end
                grid(app.BatchAxes,'on'); ylabel(app.BatchAxes,names{end},'Interpreter','none');
                else
                    axis(app.BatchAxes,'off');
                end
            end
            title(app.BatchAxes,titleText,'Interpreter','none');
        end

        function T = roundFloatCols(~, T)
            vars = T.Properties.VariableNames;
            for i = 1:numel(vars)
                col = T.(vars{i});
                if isfloat(col)
                    T.(vars{i}) = round(col, 3);
                end
            end
        end

        function [card, valLbl] = makeCard(~, parent, colIdx, titleStr, initVal, valColor)
            card = uipanel(parent, 'BackgroundColor', [1 1 1]);
            card.Layout.Column = colIdx;
            cg = uigridlayout(card, [2, 1]);
            cg.RowHeight = {18, '1x'};
            cg.Padding = [8 4 8 4];
            uilabel(cg, 'Text', titleStr, 'FontSize', 10, 'FontColor', [0.40 0.45 0.52]);
            valLbl = uilabel(cg, 'Text', initVal, 'FontSize', 13, 'FontWeight', 'bold', 'FontColor', valColor);
        end

        function onCloseRequest(app)
            app.delete();
        end
    end
end
