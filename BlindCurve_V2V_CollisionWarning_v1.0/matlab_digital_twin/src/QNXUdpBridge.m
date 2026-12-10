classdef QNXUdpBridge < handle
    % UDP bridge for the timestamp-aware QNX 8.0 V2V collision-warning app.
    % QNX input: ID,sequence,x_m,y_m,speed_mps,heading_deg,generation_time_ns
    % QNX outputs: V2V_WARNING on 5001, CTRV_PRED on 5002.

    properties
        TargetIP string = "192.168.93.131"
        TargetPort double = 5000
        WarningPort double = 5001
        DiagnosticPort double = 5002

        Enabled logical = false
        Socket
        WarningSocket
        DiagnosticSocket

        PacketsTransmitted double = 0
        WarningsReceived double = 0
        DiagnosticsReceived double = 0
        SafetyPathsReceived double = 0

        LastSentPayload string = ""
        LastError string = ""

        LastWarning struct = struct('Valid',false,'Status',"WAITING", ...
            'MinDistanceM',NaN,'TtcS',NaN,'AgeAS',NaN,'AgeBS',NaN, ...
            'ReceivedAtNs',uint64(0))
        LastSafetyPath struct = struct('Valid',false,'Direction',"NONE", ...
            'LatShiftM',0,'DecelMps2',0,'SafeMinDistanceM',NaN, ...
            'ReceivedAtNs',uint64(0))
        LastDiagnostic struct = struct('Valid',false,'Cycle',uint64(0), ...
            'QnxNowNs',uint64(0),'HorizonS',NaN,'AgeAS',NaN,'XA',NaN,'YA',NaN, ...
            'AgeBS',NaN,'XB',NaN,'YB',NaN,'ReceivedAtNs',uint64(0))

        % QNX sends one CTRV_PRED per horizon (1, 2, 5 s) every cycle.
        % Keep the newest datagram for each horizon so the QNX prediction
        % can be drawn as a path, not just its last point.
        DiagnosticHorizonsS double = [1.0 2.0 5.0]
        DiagnosticByHorizon struct = struct('Valid',{false,false,false}, ...
            'Cycle',{uint64(0),uint64(0),uint64(0)}, ...
            'HorizonS',{NaN,NaN,NaN},'XA',{NaN,NaN,NaN},'YA',{NaN,NaN,NaN}, ...
            'XB',{NaN,NaN,NaN},'YB',{NaN,NaN,NaN}, ...
            'ReceivedAtNs',{uint64(0),uint64(0),uint64(0)})

        ClockSynced logical = false
        ClockOffsetNs double = NaN
        ClockRttMs double = NaN            % RTT of the sample in use
        LastMeasuredRttMs double = NaN     % RTT of the newest reply
        BestRttMs double = Inf             % best RTT seen since last accept-all
        LastSyncAcceptedNs uint64 = uint64(0)
        SyncRepliesAccepted double = 0
        SyncRepliesIgnored double = 0
        ClockOriginTic uint64 = uint64(0)
        SyncNonce uint64 = uint64(0)
        PendingSyncT1 uint64 = uint64(0)
        LastSyncRequestNs uint64 = uint64(0)

        LastTxLocalNsA uint64 = uint64(0)
        LastTxLocalNsB uint64 = uint64(0)
        LastTxIntervalA double = NaN
        LastTxIntervalB double = NaN
    end

    methods
        function obj = QNXUdpBridge(targetIP,targetPort)
            obj.ClockOriginTic = tic;
            if nargin >= 1 && strlength(string(targetIP)) > 0
                obj.TargetIP = string(targetIP);
            end
            if nargin >= 2 && ~isempty(targetPort)
                obj.TargetPort = double(targetPort);
            end
        end

        function ok = openSocket(obj)
            ok = false;
            try
                if isempty(obj.Socket) || ~isvalid(obj.Socket)
                    obj.Socket = udpport("datagram","IPV4");
                end
                if isempty(obj.WarningSocket) || ~isvalid(obj.WarningSocket)
                    obj.WarningSocket = udpport("datagram","IPV4", ...
                        "LocalPort",obj.WarningPort);
                end
                if isempty(obj.DiagnosticSocket) || ~isvalid(obj.DiagnosticSocket)
                    obj.DiagnosticSocket = udpport("datagram","IPV4", ...
                        "LocalPort",obj.DiagnosticPort);
                end
                obj.LastError = "";
                ok = true;
            catch ME
                obj.LastError = string(ME.message);
                obj.closeSocket();
            end
        end

        function closeSocket(obj)
            names = {'Socket','WarningSocket','DiagnosticSocket'};
            for i = 1:numel(names)
                s = obj.(names{i});
                if ~isempty(s)
                    try
                        delete(s);
                    catch
                    end
                end
                obj.(names{i}) = [];
            end

            % A reopened socket must perform a fresh clock exchange.
            obj.ClockSynced = false;
            obj.ClockOffsetNs = NaN;
            obj.ClockRttMs = NaN;
            obj.LastMeasuredRttMs = NaN;
            obj.BestRttMs = Inf;
            obj.LastSyncAcceptedNs = uint64(0);
            obj.SyncRepliesAccepted = 0;
            obj.SyncRepliesIgnored = 0;
            for h = 1:numel(obj.DiagnosticByHorizon)
                obj.DiagnosticByHorizon(h).Valid = false;
            end
            obj.PendingSyncT1 = uint64(0);
            obj.LastSyncRequestNs = uint64(0);
            obj.LastTxLocalNsA = uint64(0);
            obj.LastTxLocalNsB = uint64(0);
            obj.LastTxIntervalA = NaN;
            obj.LastTxIntervalB = NaN;
        end

        function ns = localMonotonicNowNs(obj)
            ns = uint64(max(0,round(toc(obj.ClockOriginTic)*1e9)));
        end

        function ns = qnxMonotonicNowNs(obj)
            if ~obj.ClockSynced
                error('QNXUdpBridge:ClockUnsynced', ...
                    'QNX clock has not been synchronized.');
            end
            qnxNs = double(obj.localMonotonicNowNs()) + obj.ClockOffsetNs;
            if ~isfinite(qnxNs) || qnxNs < 0
                error('QNXUdpBridge:ClockMapping','Invalid QNX clock mapping.');
            end
            ns = uint64(round(qnxNs));
        end

        function sent = sendTimeSyncRequest(obj)
            sent = false;
            if isempty(obj.Socket) || ~isvalid(obj.Socket)
                if ~obj.openSocket()
                    return;
                end
            end

            obj.SyncNonce = obj.SyncNonce + uint64(1);
            t1 = obj.localMonotonicNowNs();
            msg = sprintf('TIME_SYNC,%u,%u',obj.SyncNonce,t1);
            try
                write(obj.Socket,uint8(msg),"uint8", ...
                    char(obj.TargetIP),obj.TargetPort);
                obj.PendingSyncT1 = t1;
                obj.LastSyncRequestNs = t1;
                sent = true;
                obj.LastError = "";
            catch ME
                obj.LastError = string(ME.message);
            end
        end

        function poll(obj)
            if ~obj.Enabled
                return;
            end

            % Recover sockets if they were closed or invalidated.
            if isempty(obj.Socket) || ~isvalid(obj.Socket) || ...
                    isempty(obj.WarningSocket) || ~isvalid(obj.WarningSocket) || ...
                    isempty(obj.DiagnosticSocket) || ~isvalid(obj.DiagnosticSocket)
                if ~obj.openSocket()
                    return;
                end
            end

            obj.readAvailable(obj.Socket,5000);
            obj.readAvailable(obj.WarningSocket,obj.WarningPort);
            obj.readAvailable(obj.DiagnosticSocket,obj.DiagnosticPort);

            % Re-sync every 1 s for the first 10 replies (to find a
            % low-RTT sample quickly), then every 5 s.
            nowNs = obj.localMonotonicNowNs();
            if obj.SyncRepliesAccepted + obj.SyncRepliesIgnored < 10
                syncIntervalNs = 1e9;
            else
                syncIntervalNs = 5e9;
            end
            if obj.LastSyncRequestNs == 0 || ...
                    double(nowNs-obj.LastSyncRequestNs) > syncIntervalNs
                obj.sendTimeSyncRequest();
            end
        end

        function accepted = ingestDatagram(obj,port,payload,arrivalNs)
            % Public parser entry point used by deterministic loopback tests.
            if nargin < 4 || isempty(arrivalNs)
                arrivalNs = obj.localMonotonicNowNs();
            end
            accepted = false;
            p = split(strtrim(string(payload)),',');

            if port == 5000 && numel(p) == 5 && p(1) == "TIME_SYNC_REPLY"
                nums = str2double(p(2:5));
                if any(~isfinite(nums)) || nums(1) < 0 || nums(2) < 0 || ...
                        nums(3) < 0 || nums(4) < 0
                    return;
                end
                if uint64(nums(1)) ~= obj.SyncNonce || ...
                        uint64(nums(2)) ~= obj.PendingSyncT1
                    return;
                end

                t1 = double(uint64(nums(2)));
                t2 = double(uint64(nums(3)));
                t3 = double(uint64(nums(4)));
                t4 = double(uint64(arrivalNs));
                offsetNs = ((t2-t1)+(t3-t4))/2;
                rttMs = max(0,((t4-t1)-(t3-t2))/1e6);
                obj.LastMeasuredRttMs = rttMs;
                obj.PendingSyncT1 = uint64(0); % one reply per request
                if ~isfinite(offsetNs) || offsetNs <= -1e18
                    return;
                end

                % t4 is taken when MATLAB polls, so a late poll inflates
                % the RTT and biases the offset by half the extra delay.
                % Keep the offset from a low-RTT sample: accept a reply
                % only if its RTT is close to the best seen, or if the
                % current sample is older than 30 s (allows clock drift).
                sinceAcceptS = double(uint64(arrivalNs) - ...
                    obj.LastSyncAcceptedNs) / 1e9;
                stale = obj.LastSyncAcceptedNs == 0 || sinceAcceptS > 30;
                if stale
                    obj.BestRttMs = rttMs;
                end
                if ~obj.ClockSynced || stale || ...
                        rttMs <= 1.5*obj.BestRttMs + 1.0
                    obj.ClockOffsetNs = offsetNs;
                    obj.ClockRttMs = rttMs;
                    obj.BestRttMs = min(obj.BestRttMs, rttMs);
                    obj.LastSyncAcceptedNs = uint64(arrivalNs);
                    obj.SyncRepliesAccepted = obj.SyncRepliesAccepted + 1;
                    obj.ClockSynced = true;
                    accepted = true;
                else
                    obj.SyncRepliesIgnored = obj.SyncRepliesIgnored + 1;
                end

            elseif port == obj.WarningPort && numel(p) == 8 && ...
                    p(1) == "V2V_WARNING" && p(2) == "VEHICLE_A" && ...
                    p(3) == "VEHICLE_B" && any(p(4) == ["HIGH","CLEAR","STALE"])

                v = str2double(p(5:8));
                if p(4) == "STALE"
                    % QNX may report non-finite separation/TTC while stale.
                    v(1:2) = NaN;
                    if any(~isfinite(v(3:4))) || any(v(3:4) < 0)
                        return;
                    end
                elseif any(~isfinite(v)) || any(v(1:4) < 0)
                    return;
                end

                obj.LastWarning = struct('Valid',true,'Status',p(4), ...
                    'MinDistanceM',v(1),'TtcS',v(2),'AgeAS',v(3), ...
                    'AgeBS',v(4),'ReceivedAtNs',uint64(arrivalNs));
                obj.WarningsReceived = obj.WarningsReceived + 1;
                accepted = true;

            elseif port == obj.DiagnosticPort && numel(p) == 14 && ...
                    p(1) == "CTRV_PRED"
                v = str2double(p(2:14));
                if any(~isfinite(v))
                    return;
                end
                obj.LastDiagnostic = struct('Valid',true, ...
                    'Cycle',uint64(v(1)),'QnxNowNs',uint64(v(2)), ...
                    'HorizonS',v(3),'AgeAS',v(6),'XA',v(7),'YA',v(8), ...
                    'AgeBS',v(11),'XB',v(12),'YB',v(13), ...
                    'ReceivedAtNs',uint64(arrivalNs));
                hIdx = find(abs(obj.DiagnosticHorizonsS - v(3)) < 1e-6, 1);
                if ~isempty(hIdx)
                    obj.DiagnosticByHorizon(hIdx) = struct('Valid',true, ...
                        'Cycle',uint64(v(1)),'HorizonS',v(3), ...
                        'XA',v(7),'YA',v(8),'XB',v(12),'YB',v(13), ...
                        'ReceivedAtNs',uint64(arrivalNs));
                end
                obj.DiagnosticsReceived = obj.DiagnosticsReceived + 1;
                accepted = true;

            elseif port == obj.WarningPort && numel(p) == 6 && ...
                    p(1) == "V2V_SAFETY_PATH" && p(2) == "VEHICLE_A"
                v = str2double(p(4:6));
                if any(~isfinite(v))
                    return;
                end
                obj.LastSafetyPath = struct('Valid',true,'Direction',p(3), ...
                    'LatShiftM',v(1),'DecelMps2',v(2),'SafeMinDistanceM',v(3), ...
                    'ReceivedAtNs',uint64(arrivalNs));
                obj.SafetyPathsReceived = obj.SafetyPathsReceived + 1;
                accepted = true;
            end
        end

        function snap = warningSnapshot(obj,maxAgeS)
            % Latest QNX warning with its freshness on the MATLAB clock.
            % Status is "WAITING" before the first warning and "STALE"
            % when the last warning is older than maxAgeS.
            w = obj.LastWarning;
            snap = struct('Fresh',false,'Status',"WAITING", ...
                'MinDistanceM',NaN,'TtcS',NaN,'AgeAS',NaN,'AgeBS',NaN, ...
                'WarningAgeS',NaN);
            if ~w.Valid
                return;
            end
            snap.WarningAgeS = double(obj.localMonotonicNowNs() - ...
                w.ReceivedAtNs) / 1e9;
            snap.Fresh = snap.WarningAgeS >= 0 && snap.WarningAgeS <= maxAgeS;
            if snap.Fresh
                snap.Status = upper(string(w.Status));
                snap.MinDistanceM = w.MinDistanceM;
                snap.TtcS = w.TtcS;
                snap.AgeAS = w.AgeAS;
                snap.AgeBS = w.AgeBS;
            else
                snap.Status = "STALE";
            end
        end

        function [pathA, pathB, horizons] = qnxPredictedPath(obj,maxAgeS)
            % QNX CTRV predicted positions (rows = 1, 2, 5 s ahead) from the
            % newest prediction cycle. Empty if no fresh complete cycle.
            pathA = zeros(0,2); pathB = zeros(0,2); horizons = zeros(0,1);
            d = obj.DiagnosticByHorizon;
            if ~all([d.Valid])
                return;
            end
            cycles = [d.Cycle];
            if any(cycles ~= max(cycles))
                return; % horizons from different cycles; wait for the next
            end
            nowNs = obj.localMonotonicNowNs();
            ages = double(nowNs - [d.ReceivedAtNs]) / 1e9;
            if any(ages > maxAgeS)
                return;
            end
            pathA = [[d.XA]',[d.YA]'];
            pathB = [[d.XB]',[d.YB]'];
            horizons = [d.HorizonS]';
        end

        function payload = formatPacket(~,pkt)
            required = {'VehicleID','Seq','X','Y','Speed','Heading','GenerationTimeNs'};
            for k = 1:numel(required)
                if ~isfield(pkt,required{k})
                    error('QNXUdpBridge:MissingField', ...
                        'Packet is missing %s.',required{k});
                end
            end

            vehicleID = string(pkt.VehicleID);
            if ~any(vehicleID == ["VEHICLE_A","VEHICLE_B"])
                error('QNXUdpBridge:InvalidVehicleID','Unknown vehicle ID.');
            end
            values = [double(pkt.X),double(pkt.Y),double(pkt.Speed),double(pkt.Heading)];
            if any(~isfinite(values)) || values(3) < 0
                error('QNXUdpBridge:InvalidPacket','Vehicle state contains invalid values.');
            end
            if uint64(pkt.GenerationTimeNs) == 0
                error('QNXUdpBridge:MissingTimestamp', ...
                    'GenerationTimeNs must be captured when the state is generated.');
            end

            h = mod(values(4),360.0);
            if h >= 359.995
                h = 0.0;
            end
            payload = sprintf('%s,%u,%.3f,%.3f,%.3f,%.2f,%u', ...
                char(vehicleID),uint32(pkt.Seq),values(1),values(2), ...
                values(3),h,uint64(pkt.GenerationTimeNs));
        end

        function sent = sendPacket(obj,pkt)
            sent = false;
            if ~obj.Enabled
                return;
            end
            if ~obj.ClockSynced
                obj.LastError = "Waiting for QNX monotonic clock synchronization.";
                return;
            end
            try
                payload = obj.formatPacket(pkt);
            catch ME
                obj.LastError = string(ME.message);
                return;
            end
            obj.LastSentPayload = string(payload);

            if isempty(obj.Socket) || ~isvalid(obj.Socket)
                if ~obj.openSocket()
                    return;
                end
            end

            try
                write(obj.Socket,uint8(payload),"uint8", ...
                    char(obj.TargetIP),obj.TargetPort);

                nowNs = obj.localMonotonicNowNs();
                vehicleID = string(pkt.VehicleID);
                if vehicleID == "VEHICLE_A"
                    if obj.LastTxLocalNsA > 0
                        obj.LastTxIntervalA = double(nowNs-obj.LastTxLocalNsA)/1e9;
                    end
                    obj.LastTxLocalNsA = nowNs;
                else
                    if obj.LastTxLocalNsB > 0
                        obj.LastTxIntervalB = double(nowNs-obj.LastTxLocalNsB)/1e9;
                    end
                    obj.LastTxLocalNsB = nowNs;
                end

                obj.PacketsTransmitted = obj.PacketsTransmitted + 1;
                % Avoid a Command Window write for every datagram. The latest
                % A/B intervals remain available in LastTxIntervalA/B.
                if mod(obj.PacketsTransmitted, 50) == 0
                    fprintf(['[MATLAB TX] packets=%d | A interval=%.4f s ' ...
                        '| B interval=%.4f s\n'], ...
                        obj.PacketsTransmitted, obj.LastTxIntervalA, ...
                        obj.LastTxIntervalB);
                end
                obj.LastError = "";
                sent = true;
            catch ME
                obj.LastError = string(ME.message);
            end
        end
    end

    methods (Access=private)
        function readAvailable(obj,sock,port)
            while sock.NumDatagramsAvailable > 0
                dg = read(sock,1,"uint8");
                if isempty(dg)
                    break;
                end
                obj.ingestDatagram(port,char(dg(1).Data), ...
                    obj.localMonotonicNowNs());
            end
        end
    end

    methods
        function delete(obj)
            obj.closeSocket();
        end
    end
end
