classdef OfflineFleetSimulator < handle
    % OfflineFleetSimulator adds offline-only traffic around the QNX A/B pair.
    % QNX communication and prediction remain explicitly limited to A and B.
    properties
        Road CurvedRoadModel
        Count double = 2
        LaneWidthM double = 3.6
        SpeedA double = 15
        SpeedB double = 12
        Extra struct = struct('ID',{},'XQuery',{},'X',{},'Y',{},'Speed',{}, ...
            'Heading',{},'Curvature',{},'YawRate',{},'DirSign',{},'LaneOffset',{})
    end

    methods
        function configure(obj,road,count,laneWidthM,speedA,speedB)
            obj.Road=road;
            obj.Count=max(2,round(count));
            obj.LaneWidthM=laneWidthM;
            obj.SpeedA=speedA;
            obj.SpeedB=speedB;
            obj.Extra=struct('ID',{},'XQuery',{},'X',{},'Y',{},'Speed',{}, ...
                'Heading',{},'Curvature',{},'YawRate',{},'DirSign',{},'LaneOffset',{});
            nExtra=obj.Count-2;
            if nExtra==0, return; end
            nPlus=ceil(nExtra/2); nMinus=floor(nExtra/2);
            if road.RoadType=="Hairpin"
                sMin=-12; sMax=pi*road.CurveRadiusM+12;
            else
                sMin=-48; sMax=48;
            end
            idCode=double('C');
            for j=1:nExtra
                if mod(j,2)==1
                    dir=+1; k=(j+1)/2;
                    s=sMin+12+k*(sMax-sMin-24)/(nPlus+1);
                    speed=speedB;
                else
                    dir=-1; k=j/2;
                    s=sMax-12-k*(sMax-sMin-24)/(nMinus+1);
                    speed=speedA;
                end
                laneOffset=dir*laneWidthM/2;
                [x,y,h,kappa,omega]=road.stateAtX(s,speed,dir,laneOffset);
                idCode=idCode+1;
                obj.Extra(end+1)=struct('ID',"VEHICLE_"+string(char(idCode)), ...
                    'XQuery',s,'X',x,'Y',y,'Speed',speed,'Heading',h, ...
                    'Curvature',kappa,'YawRate',omega,'DirSign',dir,'LaneOffset',laneOffset);
            end
        end

        function step(obj,dt)
            if isempty(obj.Extra), return; end
            if obj.Road.RoadType=="Hairpin"
                sMin=-12; sMax=pi*obj.Road.CurveRadiusM+12;
            else
                sMin=-48; sMax=48;
            end
            for i=1:numel(obj.Extra)
                st=obj.Extra(i);
                [x,y,h,kappa,omega,sNext]=obj.Road.stepAlongRoad(st.XQuery,st.Speed,st.DirSign,st.LaneOffset,dt);
                if sNext<sMin || sNext>sMax
                    st.DirSign=-st.DirSign;
                    st.LaneOffset=st.DirSign*obj.LaneWidthM/2;
                    sNext=min(max(sNext,sMin),sMax);
                    [x,y,h,kappa,omega]=obj.Road.stateAtX(sNext,st.Speed,st.DirSign,st.LaneOffset);
                end
                st.XQuery=sNext; st.X=x; st.Y=y; st.Heading=h;
                st.Curvature=kappa; st.YawRate=omega;
                obj.Extra(i)=st;
            end
        end

        function [gap,id1,id2]=nearestPair(obj,stateA,stateB)
            allStates=[stateA,stateB,obj.Extra];
            gap=Inf; id1=""; id2="";
            for i=1:numel(allStates)-1
                for j=i+1:numel(allStates)
                    d=hypot(allStates(i).X-allStates(j).X,allStates(i).Y-allStates(j).Y);
                    if d<gap, gap=d; id1=allStates(i).ID; id2=allStates(j).ID; end
                end
            end
        end
    end
end
