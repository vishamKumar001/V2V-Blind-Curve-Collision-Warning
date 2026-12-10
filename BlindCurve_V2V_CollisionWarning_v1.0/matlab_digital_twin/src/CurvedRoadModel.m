classdef CurvedRoadModel < handle
    % CurvedRoadModel Parametric blind curved-road geometry and visibility model.
    % Supports:
    %   1) 'Sinusoidal'   : y = A * sin(x / L), default A = 10 m, L = 25 m
    %   2) 'CircularArc'  : straight entry -> circular blind arc (radius R) -> straight exit
    %   3) 'Hairpin'      : 180-degree U-bend with straight approaches; query is path distance s
    % Provides exact arc-length stepping, tangent heading in [0, 360), curvature,
    % signed yaw rate, lane offsets, vehicle OBB corners, and LOS occlusion check.

    properties
        RoadType string = "Sinusoidal"
        AmplitudeM double = 10.0
        ScaleLengthM double = 25.0
        CurveRadiusM double = 60.0
        RoadHalfWidthM double = 3.5
        VehicleLengthM double = 4.5
        VehicleWidthM double = 1.85

        % Blind obstacle polygon (e.g., embankment/foliage inside curve blocking LOS)
        ObstacleX double
        ObstacleY double
    end

    methods
        function obj = CurvedRoadModel(roadType, amplitudeM, scaleLengthM, curveRadiusM)
            if nargin >= 1 && ~isempty(roadType)
                obj.RoadType = string(roadType);
            end
            if nargin >= 2 && ~isempty(amplitudeM)
                obj.AmplitudeM = double(amplitudeM);
            end
            if nargin >= 3 && ~isempty(scaleLengthM)
                obj.ScaleLengthM = double(scaleLengthM);
            end
            if nargin >= 4 && ~isempty(curveRadiusM)
                obj.CurveRadiusM = double(curveRadiusM);
            end
            obj.updateObstaclePolygon();
        end

        function updateObstaclePolygon(obj)
            % Define an opaque inner-curve blind-zone embankment between vehicles
            if obj.RoadType == "Sinusoidal"
                obj.ObstacleX = [-18, -4, 4, 18, 12, -12];
                obj.ObstacleY = [ -6,  4, 4, -6, -13, -13];
            elseif obj.RoadType == "Hairpin"
                th=linspace(0,pi,60); rOut=max(10,obj.CurveRadiusM-6); rIn=max(4,obj.CurveRadiusM-22);
                obj.ObstacleX=[rOut*cos(th),fliplr(rIn*cos(th))];
                obj.ObstacleY=[rOut*sin(th),fliplr(rIn*sin(th))];
            else
                % Inner cliff/foliage inside the circular curve
                th = linspace(0.25*pi, 0.75*pi, 20);
                rIn = obj.CurveRadiusM - 6.0;
                rCore = max(10.0, obj.CurveRadiusM - 24.0);
                obj.ObstacleX = [rIn * cos(th), fliplr(rCore * cos(th))];
                obj.ObstacleY = [rIn * sin(th) - obj.CurveRadiusM, fliplr(rCore * sin(th) - obj.CurveRadiusM)];
            end
        end

        function [x, y, headingDeg, curvature, yawRate] = stateAtX(obj, xQuery, speed, directionSign, laneOffsetM)
            % stateAtX Evaluate centerline + lateral lane offset state at horizontal coordinate xQuery.
            % directionSign = -1 for decreasing X (Vehicle A), +1 for increasing X (Vehicle B).
            if nargin < 5 || isempty(laneOffsetM)
                laneOffsetM = 0.0;
            end

            if obj.RoadType == "Hairpin"
                % Hairpin is parameterized by path distance s, not Cartesian x.
                R=obj.CurveRadiusM; arcLen=pi*R; xc=R; yc=xQuery; tx=0; ty=1; kappaPlusS=0;
                if xQuery>=0 && xQuery<=arcLen
                    th=xQuery/R; xc=R*cos(th); yc=R*sin(th);
                    tx=-sin(th); ty=cos(th); kappaPlusS=1/R;
                elseif xQuery>arcLen
                    xc=-R; yc=-(xQuery-arcLen); tx=0; ty=-1;
                end
                nx=-ty; ny=tx;
                x=xc+laneOffsetM*nx; y=yc+laneOffsetM*ny;
                headingDeg=mod(atan2d(directionSign*ty,directionSign*tx),360.0);
                curvature=directionSign*kappaPlusS; yawRate=speed*curvature;
                return;
            elseif obj.RoadType == "Sinusoidal"
                L = obj.ScaleLengthM;
                A = obj.AmplitudeM;
                yc  = A * sin(xQuery / L);
                dy  = (A / L) * cos(xQuery / L);
                d2y = -(A / (L^2)) * sin(xQuery / L);
            else
                % Circular curve centered at (0, -R) with arc spanning [-45, +45] deg from top
                R = obj.CurveRadiusM;
                xArcLimit = R * sin(pi / 4);
                if abs(xQuery) <= xArcLimit
                    under = max(1e-6, R^2 - xQuery^2);
                    yc  = sqrt(under) - R;
                    dy  = -xQuery / sqrt(under);
                    d2y = -(R^2) / (under^(1.5));
                elseif xQuery > xArcLimit
                    yEnd  = sqrt(R^2 - xArcLimit^2) - R;
                    dyEnd = -xArcLimit / sqrt(R^2 - xArcLimit^2);
                    yc    = yEnd + dyEnd * (xQuery - xArcLimit);
                    dy    = dyEnd;
                    d2y   = 0.0;
                else
                    yEnd  = sqrt(R^2 - xArcLimit^2) - R;
                    dyEnd = xArcLimit / sqrt(R^2 - xArcLimit^2);
                    yc    = yEnd + dyEnd * (xQuery + xArcLimit);
                    dy    = dyEnd;
                    d2y   = 0.0;
                end
            end

            % Unit tangent in +X direction: [1, dy] / norm
            tNorm = hypot(1.0, dy);
            tx = 1.0 / tNorm;
            ty = dy / tNorm;

            % Normal vector pointing left of +X direction: [-ty, tx]
            nx = -ty;
            ny = tx;

            x = xQuery + laneOffsetM * nx;
            y = yc     + laneOffsetM * ny;

            % Travel tangent vector along directionSign
            vxDir = directionSign * tx;
            vyDir = directionSign * ty;
            headingDeg = mod(atan2d(vyDir, vxDir), 360.0);
            if headingDeg >= 359.9999
                headingDeg = 0.0;
            end

            % Signed curvature of y(x) in +X direction
            kappaPlusX = d2y / ((1.0 + dy^2)^(1.5));
            % Effective curvature experienced by vehicle moving in directionSign
            curvature = directionSign * kappaPlusX;
            yawRate   = speed * curvature;
        end

        function [xNext, yNext, headingDeg, curvature, yawRate, xQueryNext] = stepAlongRoad(obj, xQuery, speed, directionSign, laneOffsetM, dt)
            % stepAlongRoad Advance along the curved road at exact arc-length ds = speed * dt.
            ds = speed * dt;
            if obj.RoadType == "Hairpin"
                xQueryNext=xQuery+directionSign*ds;
                [xNext,yNext,headingDeg,curvature,yawRate]=obj.stateAtX(xQueryNext,speed,directionSign,laneOffsetM);
                return;
            end
            [~, ~, ~, ~, ~] = obj.stateAtX(xQuery, speed, directionSign, laneOffsetM); %#ok<ASGLU>

            % Two-stage midpoint arc-length integration: dx = directionSign * ds / sqrt(1 + dy^2)
            dy1 = obj.slopeAtX(xQuery);
            dx1 = directionSign * ds / hypot(1.0, dy1);
            dyMid = obj.slopeAtX(xQuery + 0.5 * dx1);
            dx = directionSign * ds / hypot(1.0, dyMid);

            xQueryNext = xQuery + dx;
            [xNext, yNext, headingDeg, curvature, yawRate] = ...
                obj.stateAtX(xQueryNext, speed, directionSign, laneOffsetM);
        end

        function dy = slopeAtX(obj, xQuery)
            if obj.RoadType == "Sinusoidal"
                dy = (obj.AmplitudeM / obj.ScaleLengthM) * cos(xQuery / obj.ScaleLengthM);
            else
                R = obj.CurveRadiusM;
                xArcLimit = R * sin(pi / 4);
                if abs(xQuery) <= xArcLimit
                    under = max(1e-6, R^2 - xQuery^2);
                    dy = -xQuery / sqrt(under);
                elseif xQuery > xArcLimit
                    dy = -xArcLimit / sqrt(R^2 - xArcLimit^2);
                else
                    dy = xArcLimit / sqrt(R^2 - xArcLimit^2);
                end
            end
        end

        function [xc, yc, yLeft, yRight, xLeft, xRight] = sampleRoadBoundaries(obj, xMin, xMax, nPts)
            if nargin < 4, nPts = 300; end
            xGrid = linspace(xMin, xMax, nPts);
            xc = zeros(1, nPts); yc = zeros(1, nPts);
            xLeft = zeros(1, nPts); yLeft = zeros(1, nPts);
            xRight = zeros(1, nPts); yRight = zeros(1, nPts);
            for i = 1:nPts
                [xc(i), yc(i)] = obj.stateAtX(xGrid(i), 0, 1, 0);
                [xLeft(i), yLeft(i)]   = obj.stateAtX(xGrid(i), 0, 1,  obj.RoadHalfWidthM);
                [xRight(i), yRight(i)] = obj.stateAtX(xGrid(i), 0, 1, -obj.RoadHalfWidthM);
            end
        end

        function isBlocked = isLOSBlocked(obj, x1, y1, x2, y2)
            % isLOSBlocked Check if direct line-of-sight segment intersects the blind obstacle polygon.
            isBlocked = false;
            ox = obj.ObstacleX;
            oy = obj.ObstacleY;
            n = numel(ox);
            if n < 3
                return;
            end
            for i = 1:n
                j = mod(i, n) + 1;
                if CurvedRoadModel.segmentsIntersect(x1, y1, x2, y2, ox(i), oy(i), ox(j), oy(j))
                    isBlocked = true;
                    return;
                end
            end
        end

        function [cx, cy] = getVehicleBoxCorners(obj, x, y, headingDeg)
            % getVehicleBoxCorners 2D oriented bounding box (closed 5-point polygon).
            L2 = obj.VehicleLengthM / 2.0;
            W2 = obj.VehicleWidthM / 2.0;
            localX = [ L2,  L2, -L2, -L2,  L2];
            localY = [ W2, -W2, -W2,  W2,  W2];
            th = deg2rad(headingDeg);
            cx = x + localX * cos(th) - localY * sin(th);
            cy = y + localX * sin(th) + localY * cos(th);
        end
    end

    methods (Static)
        function hit = segmentsIntersect(ax, ay, bx, by, cx, cy, dx, dy)
            % Robust 2D line segment intersection test.
            d1 = CurvedRoadModel.cross2d(dx - cx, dy - cy, ax - cx, ay - cy);
            d2 = CurvedRoadModel.cross2d(dx - cx, dy - cy, bx - cx, by - cy);
            d3 = CurvedRoadModel.cross2d(bx - ax, by - ay, cx - ax, cy - ay);
            d4 = CurvedRoadModel.cross2d(bx - ax, by - ay, dx - ax, dy - ay);
            hit = ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ...
                  ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
        end

        function c = cross2d(ux, uy, vx, vy)
            c = ux * vy - uy * vx;
        end
    end
end
