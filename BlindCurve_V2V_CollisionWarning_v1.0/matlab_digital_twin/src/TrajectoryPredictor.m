classdef TrajectoryPredictor < handle
    % TrajectoryPredictor Mirror & benchmark trajectory prediction models against V2V packets:
    %   1) CV                   : Straight-line Constant Velocity (uncompensated)
    %   2) CTRV_Raw             : CTRV without message-age compensation
    %   3) CTRV_QNX_Baseline    : Age-compensated (x, y) only, heading left stale.
    %                             Name kept for compatibility; it does NOT match
    %                             the current QNX C code, which propagates x, y
    %                             and heading together (like CTRV_AgeComp_Fixed).
    %   4) CTRV_AgeComp_Fixed   : Consistent (x, y, theta) age compensation + CTRV
    %   5) CTRV_Uncertainty     : Consistent age-compensated CTRV + GPS/heading covariance propagation

    properties
        PredictionHorizonS double = 5.0
        PredictionStepS double = 0.05
        CollisionThresholdM double = 4.0
        MessageTimeoutS double = 0.5
        MaxCompensationS double = 0.5
        YawSmoothingAlpha double = 0.40   % Exponential smoothing on yaw rate (1.0 = raw finite diff)
        CollisionProbThreshold double = 0.15

        StateA struct
        StateB struct
    end

    methods
        function obj = TrajectoryPredictor()
            obj.reset();
        end

        function reset(obj)
            obj.StateA = obj.emptyVehicleState();
            obj.StateB = obj.emptyVehicleState();
        end

        function updateFromPacket(obj, pkt, rxTimeS)
            % updateFromPacket Process an incoming V2V packet just like the QNX receiver.
            if pkt.VehicleID == "VEHICLE_A"
                v = obj.StateA;
            else
                v = obj.StateB;
            end

            v.X       = pkt.X;
            v.Y       = pkt.Y;
            v.Speed   = pkt.Speed;
            v.Heading = pkt.Heading;
            v.GpsSigmaM = pkt.GpsSigmaM;

            % Estimate yaw rate from consecutive headings (using TxTimeS if available, else rxTimeS)
            timeStamp = pkt.TxTimeS;
            headRad = deg2rad(v.Heading);
            if ~v.HeadingValid
                v.PrevHeadingRad  = headRad;
                v.PrevHeadingTime = timeStamp;
                v.YawRate         = 0.0;
                v.HeadingValid    = true;
            else
                dt = timeStamp - v.PrevHeadingTime;
                if dt > 0.001 && dt <= obj.MessageTimeoutS
                    diffDeg = TrajectoryPredictor.normalizeHeadingDiff(rad2deg(headRad - v.PrevHeadingRad));
                    rawOmega = deg2rad(diffDeg) / dt;
                    if v.YawRate == 0.0
                        v.YawRate = rawOmega;
                    else
                        a = obj.YawSmoothingAlpha;
                        v.YawRate = a * rawOmega + (1.0 - a) * v.YawRate;
                    end
                elseif dt > obj.MessageTimeoutS
                    v.YawRate = 0.0;
                end
                v.PrevHeadingRad  = headRad;
                v.PrevHeadingTime = timeStamp;
            end

            v.LastTxTimeS = pkt.TxTimeS;
            v.LastRxTimeS = rxTimeS;
            v.Received    = true;

            if pkt.VehicleID == "VEHICLE_A"
                obj.StateA = v;
            else
                obj.StateB = v;
            end
        end

        function res = evaluateAllModels(obj, currentTimeS, useTxAge)
            % evaluateAllModels Run all 5 models over [0, 5.0] s at 0.05 s steps.
            if nargin < 3 || isempty(useTxAge)
                useTxAge = true; % true = true end-to-end age (t - TxTime); false = QNX local RX age (t - RxTime)
            end
            res = struct('Ready', false, 'FreshA', false, 'FreshB', false, ...
                'AgeA_S', NaN, 'AgeB_S', NaN);

            if ~obj.StateA.Received || ~obj.StateB.Received
                return;
            end

            if useTxAge
                ageA = max(0.0, currentTimeS - obj.StateA.LastTxTimeS);
                ageB = max(0.0, currentTimeS - obj.StateB.LastTxTimeS);
            else
                ageA = max(0.0, currentTimeS - obj.StateA.LastRxTimeS);
                ageB = max(0.0, currentTimeS - obj.StateB.LastRxTimeS);
            end

            freshA = (ageA <= obj.MessageTimeoutS);
            freshB = (ageB <= obj.MessageTimeoutS);
            res.FreshA = freshA;
            res.FreshB = freshB;
            res.AgeA_S = ageA;
            res.AgeB_S = ageB;

            if ~freshA || ~freshB
                return;
            end
            res.Ready = true;

            nSteps = round(obj.PredictionHorizonS / obj.PredictionStepS);
            tVec = (0:nSteps)' * obj.PredictionStepS;

            compAgeA = min(obj.MaxCompensationS, ageA);
            compAgeB = min(obj.MaxCompensationS, ageB);

            % 1. CV (uncompensated straight-line)
            [cvAx, cvAy] = TrajectoryPredictor.rolloutCV(obj.StateA, tVec);
            [cvBx, cvBy] = TrajectoryPredictor.rolloutCV(obj.StateB, tVec);
            res.CV = obj.summarizePair(tVec, cvAx, cvAy, cvBx, cvBy);

            % 2. CTRV Raw (uncompensated)
            [rAx, rAy] = TrajectoryPredictor.rolloutCTRV(obj.StateA, tVec);
            [rBx, rBy] = TrajectoryPredictor.rolloutCTRV(obj.StateB, tVec);
            res.CTRV_Raw = obj.summarizePair(tVec, rAx, rAy, rBx, rBy);

            % 3. CTRV QNX Baseline (compensates X,Y only, leaves Heading stale)
            [bAx, bAy] = TrajectoryPredictor.stepCTRVPoint(obj.StateA, compAgeA);
            [bBx, bBy] = TrajectoryPredictor.stepCTRVPoint(obj.StateB, compAgeB);
            qnxA = obj.StateA; qnxA.X = bAx; qnxA.Y = bAy;
            qnxB = obj.StateB; qnxB.X = bBx; qnxB.Y = bBy;
            [qAx, qAy] = TrajectoryPredictor.rolloutCTRV(qnxA, tVec);
            [qBx, qBy] = TrajectoryPredictor.rolloutCTRV(qnxB, tVec);
            res.CTRV_QNX_Baseline = obj.summarizePair(tVec, qAx, qAy, qBx, qBy);

            % 4. CTRV Age-Compensated Fixed (compensates X, Y, AND Heading consistently)
            [fAx, fAy, fAh] = TrajectoryPredictor.stepCTRVPoint(obj.StateA, compAgeA);
            [fBx, fBy, fBh] = TrajectoryPredictor.stepCTRVPoint(obj.StateB, compAgeB);
            fixA = obj.StateA; fixA.X = fAx; fixA.Y = fAy; fixA.Heading = fAh;
            fixB = obj.StateB; fixB.X = fBx; fixB.Y = fBy; fixB.Heading = fBh;
            [cAx, cAy] = TrajectoryPredictor.rolloutCTRV(fixA, tVec);
            [cBx, cBy] = TrajectoryPredictor.rolloutCTRV(fixB, tVec);
            res.CTRV_Fixed = obj.summarizePair(tVec, cAx, cAy, cBx, cBy);

            % 5. Uncertainty-Aware CTRV (propagates GPS + process uncertainty)
            res.CTRV_Uncertainty = obj.evaluateUncertaintyCTRV(fixA, fixB, compAgeA, compAgeB, tVec);
        end
    end

    methods (Access = private)
        function v = emptyVehicleState(~)
            v = struct('X', 0, 'Y', 0, 'Speed', 0, 'Heading', 0, ...
                'YawRate', 0, 'PrevHeadingRad', 0, 'PrevHeadingTime', 0, ...
                'HeadingValid', false, 'LastTxTimeS', 0, 'LastRxTimeS', 0, ...
                'Received', false, 'GpsSigmaM', 0.0);
        end

        function out = summarizePair(obj, tVec, ax, ay, bx, by)
            d = hypot(bx - ax, by - ay);
            [dMin, idx] = min(d);
            out = struct();
            out.TimeVec    = tVec;
            out.TrajA      = [ax, ay];
            out.TrajB      = [bx, by];
            out.Separation = d;
            out.MinSepM    = dMin;
            out.TClosestS  = tVec(idx);
            out.Warning    = (dMin <= obj.CollisionThresholdM);
        end

        function out = evaluateUncertaintyCTRV(obj, fixA, fixB, ageA, ageB, tVec)
            % Propagate 2D positional uncertainty from GPS sigma + yaw/speed process growth
            baseOut = obj.summarizePair(tVec, ...
                TrajectoryPredictor.rolloutCTRV(fixA, tVec), ...
                zeros(size(tVec)), zeros(size(tVec)), zeros(size(tVec))); % placeholder overwritten below

            [ax, ay] = TrajectoryPredictor.rolloutCTRV(fixA, tVec);
            [bx, by] = TrajectoryPredictor.rolloutCTRV(fixB, tVec);
            out = obj.summarizePair(tVec, ax, ay, bx, by);

            n = numel(tVec);
            sigA0 = max(0.25, fixA.GpsSigmaM);
            sigB0 = max(0.25, fixB.GpsSigmaM);

            % Uncertainty grows with age + prediction horizon (0.35 m/s effective process growth)
            sigA = hypot(sigA0, 0.35 * (tVec + ageA));
            sigB = hypot(sigB0, 0.35 * (tVec + ageB));
            sigRel = hypot(sigA, sigB); % Combined 1-sigma relative distance uncertainty

            % Conservative lower-95% separation bound (2-sigma) and collision probability approx
            dLower95 = max(0.0, out.Separation - 1.96 * sigRel);
            % Normal approximation of P(D <= threshold) along center-to-center line
            z = (obj.CollisionThresholdM - out.Separation) ./ max(0.05, sigRel);
            probColl = 0.5 * (1 + erf(z / sqrt(2)));

            [maxProb, pIdx] = max(probColl);
            [minLow95, lIdx] = min(dLower95);

            out.SigmaA           = sigA;
            out.SigmaB           = sigB;
            out.SigmaRel         = sigRel;
            out.Lower95Sep       = dLower95;
            out.MinLower95SepM   = minLow95;
            out.TMinLower95S     = tVec(lIdx);
            out.CollisionProb    = probColl;
            out.MaxCollisionProb = maxProb;
            out.TMaxProbS        = tVec(pIdx);
            out.Warning          = (out.MinSepM <= obj.CollisionThresholdM) || (maxProb >= obj.CollisionProbThreshold);
            baseOut = out; %#ok<NASGU>
        end
    end

    methods (Static)
        function diff = normalizeHeadingDiff(diff)
            diff = mod(diff + 180.0, 360.0) - 180.0;
        end

        function [px, py] = rolloutCV(st, tVec)
            th = deg2rad(st.Heading);
            px = st.X + st.Speed * cos(th) * tVec;
            py = st.Y + st.Speed * sin(th) * tVec;
        end

        function [px, py] = rolloutCTRV(st, tVec)
            th = deg2rad(st.Heading);
            om = st.YawRate;
            if abs(om) < 1e-4
                px = st.X + st.Speed * cos(th) * tVec;
                py = st.Y + st.Speed * sin(th) * tVec;
            else
                px = st.X + (st.Speed / om) * (sin(th + om * tVec) - sin(th));
                py = st.Y + (st.Speed / om) * (cos(th) - cos(th + om * tVec));
            end
        end

        function [nx, ny, nHeadingDeg] = stepCTRVPoint(st, dt)
            th = deg2rad(st.Heading);
            om = st.YawRate;
            if abs(om) < 1e-4
                nx = st.X + st.Speed * cos(th) * dt;
                ny = st.Y + st.Speed * sin(th) * dt;
            else
                nx = st.X + (st.Speed / om) * (sin(th + om * dt) - sin(th));
                ny = st.Y + (st.Speed / om) * (cos(th) - cos(th + om * dt));
            end
            nHeadingDeg = mod(st.Heading + rad2deg(om * dt), 360.0);
        end
    end
end
