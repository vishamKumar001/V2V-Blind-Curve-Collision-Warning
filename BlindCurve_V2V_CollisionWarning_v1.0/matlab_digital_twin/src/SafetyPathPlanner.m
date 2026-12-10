classdef SafetyPathPlanner
    % SafetyPathPlanner Real-time advisory Safety Path generator for Vehicle A.
    % Given Vehicle A's state, Vehicle B's CTRV predicted trajectory + uncertainty,
    % and the curved road geometry, evaluates a deterministic library of smooth
    % quintic lateral-shift + deceleration maneuvers (after human reaction time)
    % and selects the lowest-effort drivable, collision-free safety path.

    properties (Constant)
        HorizonS       = 5.0
        StepS          = 0.05
        MaxLatAccelMps2 = 5.4     % ~0.55g safe lateral grip limit
        RoadEdgeMarginM = 0.20    % Margin inside outer road edge
        SafeBodyRadiusM = 1.05    % Effective half-width+buffer per vehicle (2*1.05 = 2.10 m body clearance)
        % Traffic side: "LEFT" for left-hand traffic (India, UK, Japan...),
        % "RIGHT" for right-hand traffic. Vehicle A's normal escape is
        % towards its own kerb; the opposite side is a last resort.
        % Keep in line with V2V_TRAFFIC_SIDE on the QNX target.
        TrafficSide = "LEFT"
    end

    methods (Static)
        function plan = planForVehicleA(road, stateA, predRes, reactionTimeS)
            % planForVehicleA Compute best advisory Safety Path for Vehicle A.
            if nargin < 4 || isempty(reactionTimeS)
                reactionTimeS = 0.35;
            end

            plan = struct( ...
                'Available', false, ...
                'Needed', false, ...
                'ManeuverLabel', "Keep Lane (No Risk)", ...
                'Direction', "NONE", ...
                'TargetLaneOffsetM', stateA.LaneOffset, ...
                'TargetDecelMps2', 0.0, ...
                'ShiftDurationS', 1.8, ...
                'PredictedSafeMinSepM', NaN, ...
                'BodyClearanceM', NaN, ...
                'MaxLatAccelMps2', 0.0, ...
                'PathXY', zeros(0, 2), ...
                'TimeVec', zeros(0, 1));

            if isempty(predRes) || ~isfield(predRes, 'Ready') || ~predRes.Ready
                return;
            end

            % Use Uncertainty-Aware CTRV if available, else Fixed CTRV
            if isfield(predRes, 'CTRV_Uncertainty')
                predB = predRes.CTRV_Uncertainty;
                predA = predRes.CTRV_Fixed;
                sigRel = predB.SigmaRel;
            else
                predB = predRes.CTRV_Fixed;
                predA = predRes.CTRV_Fixed;
                sigRel = zeros(size(predB.TimeVec));
            end

            warningTriggered = predA.Warning || predB.Warning;
            if ~warningTriggered
                return;
            end
            plan.Needed = true;

            tVec = predB.TimeVec(:);
            nSteps = numel(tVec);
            trajB = predB.TrajB;

            % Max allowable lateral offset inside road boundary for Vehicle A
            maxAbsOffset = max(0.0, road.RoadHalfWidthM - road.VehicleWidthM / 2.0 - SafetyPathPlanner.RoadEdgeMarginM);
            currOff = stateA.LaneOffset;

            % Positive normal (+n) is Vehicle A's RIGHT side across Sinusoidal, CircularArc, and Hairpin.
            % kerbSign: direction of A's own kerb (+1 = right, -1 = left).
            if SafetyPathPlanner.TrafficSide == "RIGHT"
                kerbSign = 1.0;  kerbName = "Right"; otherName = "Left";
                kerbDir = "RIGHT"; otherDir = "LEFT";
            else
                kerbSign = -1.0; kerbName = "Left";  otherName = "Right";
                kerbDir = "LEFT";  otherDir = "RIGHT";
            end
            clampOff = @(n) min(maxAbsOffset, max(-maxAbsOffset, n));
            kerbMax    = clampOff(currOff + kerbSign * 3.2);
            kerbMid    = clampOff(currOff + kerbSign * 2.2);
            kerbGentle = clampOff(currOff + kerbSign * 1.5);
            otherMid   = clampOff(currOff - kerbSign * 2.2);

            % Candidate library: {Label, Dir, TargetOffset, Decel(m/s^2), ShiftDur(s), EffortPenalty}
            % Same manoeuvres and penalties as before, with the kerb side first
            % and the opposite (oncoming-lane) side as the last resort.
            candidates = {
                "Brake in Lane (-3.5 m/s^2)",                                    "BRAKE",  currOff,    3.5, 1.8, 1.0;
                "Gentle " + kerbName + " (1.5m) + Mild Brake",                   kerbDir,  kerbGentle, 2.0, 2.0, 1.5;
                kerbName + " Corridor (2.2m) + Moderate Brake",                  kerbDir,  kerbMid,    2.8, 1.8, 2.2;
                "Full " + kerbName + " Shoulder + Firm Brake",                   kerbDir,  kerbMax,    4.0, 1.6, 3.0;
                "Full " + kerbName + " Shoulder + Hard Brake",                   kerbDir,  kerbMax,    5.5, 1.4, 4.0;
                otherName + " Evasive Shift (2.2m, last resort) + Brake",        otherDir, otherMid,   3.5, 1.8, 5.5
            };

            bestScore = Inf;
            bestCand = [];

            for c = 1:size(candidates, 1)
                lbl    = candidates{c, 1};
                dirStr = candidates{c, 2};
                targN  = candidates{c, 3};
                decel  = candidates{c, 4};
                shDur  = candidates{c, 5};
                effort = candidates{c, 6};

                if abs(targN) > maxAbsOffset + 1e-6
                    continue;
                end

                [pathXY, maxLatAcc] = SafetyPathPlanner.rolloutCandidate( ...
                    road, stateA, tVec, reactionTimeS, targN, shDur, decel);

                if maxLatAcc > SafetyPathPlanner.MaxLatAccelMps2
                    continue;
                end

                dists = hypot(trajB(1:nSteps, 1) - pathXY(:, 1), trajB(1:nSteps, 2) - pathXY(:, 2));
                minDist = min(dists);
                % Buffered separation accounts for GPS/prediction uncertainty (capped at 1.2m so feasible paths exist)
                effMargin = min(1.2, 0.5 * sigRel);
                minBuffered = min(dists - effMargin);
                bodyClear = minDist - 2.0 * SafetyPathPlanner.SafeBodyRadiusM;

                % Score: heavily reward avoiding body collision and achieving >= 4m if road width allows
                if bodyClear <= 0.0
                    riskCost = 1000.0 + 200.0 * abs(bodyClear);
                elseif minDist < 4.0
                    riskCost = 40.0 * (4.0 - minDist);
                else
                    riskCost = 0.0;
                end

                if minBuffered < 2.2
                    riskCost = riskCost + 25.0 * (2.2 - minBuffered);
                end

                score = riskCost + effort;
                if score < bestScore
                    bestScore = score;
                    bestCand = struct( ...
                        'Available', bodyClear > 0.0, ...
                        'Needed', true, ...
                        'ManeuverLabel', lbl, ...
                        'Direction', dirStr, ...
                        'TargetLaneOffsetM', targN, ...
                        'TargetDecelMps2', decel, ...
                        'ShiftDurationS', shDur, ...
                        'PredictedSafeMinSepM', minDist, ...
                        'BodyClearanceM', bodyClear, ...
                        'MaxLatAccelMps2', maxLatAcc, ...
                        'PathXY', pathXY, ...
                        'TimeVec', tVec);
                end
            end

            if ~isempty(bestCand)
                plan = bestCand;
            end
        end

        function [pathXY, maxLatAcc] = rolloutCandidate(road, stateA, tVec, reactS, targetOffset, shiftDur, decel)
            % rolloutCandidate Simulate Vehicle A along curved road with smooth quintic lane shift + braking.
            nSteps = numel(tVec);
            pathXY = zeros(nSteps, 2);

            xq = stateA.XQuery;
            v  = stateA.Speed;
            n0 = stateA.LaneOffset;
            dn = targetOffset - n0;

            maxLatAcc = 0.0;
            [x0, y0] = road.stateAtX(xq, v, stateA.DirSign, n0);
            pathXY(1, :) = [x0, y0];

            for k = 2:nSteps
                dt = tVec(k) - tVec(k - 1);
                t  = tVec(k);

                if t <= reactS
                    tau = 0.0;
                    vCurr = v;
                    nCurr = n0;
                    nDotDot = 0.0;
                else
                    tMan = t - reactS;
                    vCurr = max(0.0, v - decel * tMan);
                    tau = min(1.0, tMan / max(0.2, shiftDur));
                    % Quintic smoothstep: s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
                    sPoly = 10*tau^3 - 15*tau^4 + 6*tau^5;
                    nCurr = n0 + dn * sPoly;
                    if tau < 1.0
                        sDD = 60*tau - 180*tau^2 + 120*tau^3;
                        nDotDot = dn * sDD / (shiftDur^2);
                    else
                        nDotDot = 0.0;
                    end
                end

                vStep = 0.5 * (vCurr + max(0.0, v - decel * max(0.0, tVec(k-1) - reactS)));
                [xk, yk, ~, kappa, ~, xq] = road.stepAlongRoad(xq, vStep, stateA.DirSign, nCurr, dt);
                pathXY(k, :) = [xk, yk];

                latAcc = abs((vCurr^2) * abs(kappa)) + abs(nDotDot);
                if latAcc > maxLatAcc
                    maxLatAcc = latAcc;
                end
            end
        end
    end
end
