
classdef V2VChannelSimulator < handle
    % V2VChannelSimulator
    % Simulates V2V BSM transmission with configurable GPS noise,
    % heading noise, asymmetric one-way delay, jitter and packet loss.
    %
    % Outputs:
    %   deliveredPackets - packets delivered through simulated channel
    %   generatedCount   - number of packets generated
    %   generatedPackets - packets generated before channel impairment
    %
    % Existing two-output calls remain compatible.

    properties
        TxPeriodS double = 0.10
        GpsSigmaM double = 0.0
        HeadingNoiseDeg double = 0.0

        DelayMeanMsA double = 40.0
        DelayMeanMsB double = 60.0
        JitterStdMs double = 10.0

        PacketLossProbA double = 0.0
        PacketLossProbB double = 0.0

        LastTxTimeS double = -Inf

        SeqA double = 0
        SeqB double = 0

        PacketsSentA double = 0
        PacketsSentB double = 0

        PacketsDroppedA double = 0
        PacketsDroppedB double = 0

        PacketsDeliveredA double = 0
        PacketsDeliveredB double = 0

        InFlightQueue struct
    end

    methods

        function obj = V2VChannelSimulator(cfg)

            if nargin >= 1 && isstruct(cfg)
                obj.applyConfig(cfg);
            end

            obj.reset();
        end

        function applyConfig(obj, cfg)

            names = {'TxPeriodS', 'GpsSigmaM', ...
                'HeadingNoiseDeg', 'DelayMeanMsA', ...
                'DelayMeanMsB', 'JitterStdMs', ...
                'PacketLossProbA', 'PacketLossProbB'};

            for i = 1:numel(names)

                f = names{i};

                if isfield(cfg, f)
                    obj.(f) = cfg.(f);
                end

            end
        end

        function reset(obj)

            obj.LastTxTimeS = -Inf;

            obj.SeqA = 0;
            obj.SeqB = 0;

            obj.PacketsSentA = 0;
            obj.PacketsSentB = 0;

            obj.PacketsDroppedA = 0;
            obj.PacketsDroppedB = 0;

            obj.PacketsDeliveredA = 0;
            obj.PacketsDeliveredB = 0;

            obj.InFlightQueue = struct( ...
                'VehicleID', {}, ...
                'Seq', {}, ...
                'TxTimeS', {}, ...
                'GenerationTimeNs', {}, ...
                'ArrivalTimeS', {}, ...
                'X', {}, ...
                'Y', {}, ...
                'Speed', {}, ...
                'Heading', {}, ...
                'TrueYawRate', {}, ...
                'GpsSigmaM', {});
        end

        function [deliveredPackets, generatedCount, generatedPackets] = ...
                step(obj, simTimeS, stateA, stateB, generationTimeFcn)

            % Optional callback captures QNX-domain timestamp
            % at the instant each packet is generated.

            if nargin < 5
                generationTimeFcn = [];
            end

            generatedCount = 0;

            % Empty packet arrays with the correct structure.

            generatedPackets = obj.InFlightQueue([]);
            deliveredPackets = obj.InFlightQueue([]);

            % Generate packets at the configured transmission interval.

            if (simTimeS - obj.LastTxTimeS) >= ...
                    (obj.TxPeriodS - 1e-9)

                obj.LastTxTimeS = simTimeS;

                % Generate Vehicle A packet.

                pktA = obj.createPacket( ...
                    simTimeS, stateA, true, generationTimeFcn);

                % Generate Vehicle B packet.

                pktB = obj.createPacket( ...
                    simTimeS, stateB, false, generationTimeFcn);

                % Return both generated packets immediately.
                % These are independent of simulated channel loss.

                generatedPackets = [pktA, pktB];

                generatedCount = numel(generatedPackets);

                % Apply simulated network conditions independently.

                obj.enqueuePacket(pktA, true);
                obj.enqueuePacket(pktB, false);

            end

            % Check which packets have arrived.

            if isempty(obj.InFlightQueue)
                return;
            end

            arrivedMask = ...
                ([obj.InFlightQueue.ArrivalTimeS] <= simTimeS + 1e-9);

            if any(arrivedMask)

                deliveredPackets = obj.InFlightQueue(arrivedMask);

                % Sort packets by arrival time.

                [~, order] = sort( ...
                    [deliveredPackets.ArrivalTimeS]);

                deliveredPackets = deliveredPackets(order);

                % Remove delivered packets from the queue.

                obj.InFlightQueue = ...
                    obj.InFlightQueue(~arrivedMask);

                % Update delivery statistics.

                for k = 1:numel(deliveredPackets)

                    if deliveredPackets(k).VehicleID == "VEHICLE_A"

                        obj.PacketsDeliveredA = ...
                            obj.PacketsDeliveredA + 1;

                    else

                        obj.PacketsDeliveredB = ...
                            obj.PacketsDeliveredB + 1;

                    end

                end
            end
        end
    end

    methods (Access = private)

        function pkt = createPacket(obj, txTimeS, st, isA, generationTimeFcn)

            % Generate sequence number and select vehicle parameters.

            if isA

                obj.SeqA = obj.SeqA + 1;
                seq = obj.SeqA;

                obj.PacketsSentA = obj.PacketsSentA + 1;

            else

                obj.SeqB = obj.SeqB + 1;
                seq = obj.SeqB;

                obj.PacketsSentB = obj.PacketsSentB + 1;

            end

            % Apply sensor measurement noise.

            noisyX = st.X + obj.GpsSigmaM * randn();

            noisyY = st.Y + obj.GpsSigmaM * randn();

            noisyH = mod( ...
                st.Heading + obj.HeadingNoiseDeg * randn(), 360.0);

            if noisyH >= 359.9999
                noisyH = 0.0;
            end

            % Capture generation timestamp.
            % It must not be refreshed during delayed delivery.

            generationTimeNs = uint64(0);

            if ~isempty(generationTimeFcn)

                generationTimeNs = uint64(generationTimeFcn());

            end

            % Construct the generated packet.

            pkt = struct( ...
                'VehicleID', string(st.ID), ...
                'Seq', seq, ...
                'TxTimeS', txTimeS, ...
                'GenerationTimeNs', generationTimeNs, ...
                'ArrivalTimeS', txTimeS, ...
                'X', noisyX, ...
                'Y', noisyY, ...
                'Speed', st.Speed, ...
                'Heading', noisyH, ...
                'TrueYawRate', st.YawRate, ...
                'GpsSigmaM', obj.GpsSigmaM);

        end

        function enqueuePacket(obj, pkt, isA)

            % Select channel parameters.

            if isA

                lossP = obj.PacketLossProbA;
                delayMs = obj.DelayMeanMsA;

            else

                lossP = obj.PacketLossProbB;
                delayMs = obj.DelayMeanMsB;

            end

            % Apply simulated packet loss.
            % The generated packet still exists and is available
            % through generatedPackets.

            if rand() < lossP

                if isA

                    obj.PacketsDroppedA = ...
                        obj.PacketsDroppedA + 1;

                else

                    obj.PacketsDroppedB = ...
                        obj.PacketsDroppedB + 1;

                end

                return;
            end

            % Calculate network delay and jitter.

            totalDelayS = max(0.0, ...
                (delayMs + obj.JitterStdMs * randn()) / 1000.0);

            % Preserve the original generation timestamp.

            pkt.ArrivalTimeS = pkt.TxTimeS + totalDelayS;

            % Add packet to the in-flight queue.

            obj.InFlightQueue(end+1) = pkt;

        end
    end
end
