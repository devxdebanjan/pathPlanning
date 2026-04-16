% File: checkCollisionExternal.m
%function isCollision = checkCollisionExternal(config, robot, env)
    % CHECKCOLLISIONEXTERNAL Determines if the robot intersects with obstacles.
    % config: 6x1 column vector of joint states
    % robot:  rigidBodyTree object
    % env:    cell array of collisionBoxes representing obstacles
    
    % Use MATLAB's built-in rigidBodyTree collision checking.
    % 'IgnoreSelfCollision' is CRITICAL here. Without it, checking the robot 
    % against itself 2000 times will freeze the simulation.
    %collisionMatrix = checkCollision(robot, config, env, 'IgnoreSelfCollision', 'on');
    
    % If any element in the matrix is true (1), a collision has occurred.
    %isCollision = any(collisionMatrix(:)); 
%end


%% --------------------------------------------------------
% File: checkCollisionExternal.m
function isCollision = checkCollisionExternal(config, robot, env)
    % CHECKCOLLISIONEXTERNAL Determines if the robot intersects with obstacles.
    % Uses a custom Gilbert-Johnson-Keerthi (GJK) algorithm from scratch.
    
    % 1. Construct Oriented Bounding Boxes (OBBs) for the robot links
    robotOBBs = getRobotOBBs(config, robot);
    
    % 2. Construct OBBs for the environment obstacles
    envOBBs = getEnvOBBs(env);
    
    % 3. Check every robot body against every obstacle using GJK
    isCollision = false;
    for i = 1:length(robotOBBs)
        for j = 1:length(envOBBs)
            if checkGJK(robotOBBs(i), envOBBs(j))
                isCollision = true;
                return; % Exit immediately upon first detected collision
            end
        end
    end
end

% =========================================================================
% CORE ALGORITHM: GILBERT-JOHNSON-KEERTHI (GJK)
% =========================================================================
function intersect = checkGJK(obbA, obbB)
    % Initial search direction: from center of A to center of B
    d = obbB.Center - obbA.Center;
    if norm(d) < 1e-6
        d = [1; 0; 0]; % Fallback if centers perfectly overlap
    end
    
    % Get the first point in the Minkowski Difference
    A = minkowskiSupport(obbA, obbB, d);
    simplex = A;
    
    % Search towards the origin
    d = -A;
    
    maxIter = 50; % Failsafe to prevent infinite loops
    for iter = 1:maxIter
        % Get furthest point in the new direction
        A = minkowskiSupport(obbA, obbB, d);
        
        % If the new point doesn't cross the origin, collision is impossible
        if dot(A, d) < 0
            intersect = false;
            return;
        end
        
        % Add the new point to the front of the simplex
        simplex = [A, simplex];
        
        % Check if simplex contains the origin, and update direction
        [simplex, d, containsOrigin] = doSimplex(simplex);
        
        if containsOrigin
            intersect = true;
            return;
        end
        
        % Failsafe: if direction becomes negligible, they are touching
        if norm(d) < 1e-6
            intersect = true;
            return;
        end
    end
    intersect = false;
end

% -------------------------------------------------------------------------
% GJK: Simplex Solver
% Determines if the origin is enclosed by the current points, or updates
% the search direction by dropping unneeded points.
% -------------------------------------------------------------------------
function [simp, d, containsOrigin] = doSimplex(simp)
    containsOrigin = false;
    nPoints = size(simp, 2);
    
    A = simp(:,1); % The most recently added point
    AO = -A;       % Vector from A towards the origin
    
    if nPoints == 2 % ---- LINE [A, B] ----
        B = simp(:,2);
        AB = B - A;
        
        % Direction perpendicular to AB towards Origin
        d = cross(cross(AB, AO), AB);
        if norm(d) < 1e-6
            containsOrigin = true; % Origin lies exactly on the line
        end
        
    elseif nPoints == 3 % ---- TRIANGLE [A, B, C] ----
        B = simp(:,2);
        C = simp(:,3);
        AB = B - A;
        AC = C - A;
        ABC = cross(AB, AC); % Triangle Normal
        
        % Edge normals pointing outward
        edgeAC = cross(ABC, AC);
        edgeAB = cross(AB, ABC);
        
        if dot(edgeAC, AO) > 0
            if dot(AC, AO) > 0
                simp = [A, C];
                d = cross(cross(AC, AO), AC);
            else
                % Re-check AB just in case (Star configuration)
                if dot(AB, AO) > 0
                    simp = [A, B];
                    d = cross(cross(AB, AO), AB);
                else
                    simp = A;
                    d = AO;
                end
            end
        elseif dot(edgeAB, AO) > 0
            if dot(AB, AO) > 0
                simp = [A, B];
                d = cross(cross(AB, AO), AB);
            else
                simp = A;
                d = AO;
            end
        else
            % Origin is vertically aligned with the triangle interior
            if dot(ABC, AO) > 0
                simp = [A, B, C];
                d = ABC;
            else
                simp = [A, C, B]; % Swap B/C to keep normal pointing outward
                d = -ABC;
            end
        end
        
    elseif nPoints == 4 % ---- TETRAHEDRON [A, B, C, D] ----
        B = simp(:,2); C = simp(:,3); D = simp(:,4);
        AB = B - A; AC = C - A; AD = D - A;
        
        % Calculate outward normals of the three faces connected to A
        ABC = cross(AB, AC);
        ACD = cross(AC, AD);
        ADB = cross(AD, AB);
        
        % If origin is outside any face, reduce to that face (Triangle)
        if dot(ABC, AO) > 0
            simp = [A, B, C];
            [simp, d, containsOrigin] = doSimplex(simp);
        elseif dot(ACD, AO) > 0
            simp = [A, C, D];
            [simp, d, containsOrigin] = doSimplex(simp);
        elseif dot(ADB, AO) > 0
            simp = [A, D, B];
            [simp, d, containsOrigin] = doSimplex(simp);
        else
            % Origin is completely trapped inside the tetrahedron
            containsOrigin = true;
            d = [0; 0; 0];
        end
    end
end

% -------------------------------------------------------------------------
% GJK: Minkowski Support
% Subtracts the furthest point of Shape B from the furthest point of Shape A
% -------------------------------------------------------------------------
function pt = minkowskiSupport(obbA, obbB, d)
    ptA = getFarthestOBBPoint(obbA, d);
    ptB = getFarthestOBBPoint(obbB, -d);
    pt = ptA - ptB;
end

% -------------------------------------------------------------------------
% GJK: Shape Support Function
% Finds the vertex of the OBB furthest in the given direction 'd'
% -------------------------------------------------------------------------
function pt = getFarthestOBBPoint(obb, d)
    % Project direction onto the box's local axes
    d_local = obb.Axes' * d;
    
    % Determine which quadrant the direction points towards (+1 or -1)
    sign_d = sign(d_local);
    sign_d(sign_d == 0) = 1; % Handle exactly 0 to avoid collapsing
    
    % Shift from the center to the furthest corner
    pt = obb.Center + obb.Axes * (sign_d .* obb.HalfExtents);
end

% =========================================================================
% HELPER: EXTRACT ROBOT OBBs FROM FORWARD KINEMATICS
% =========================================================================
function obbs = getRobotOBBs(config, robot)
    obbs = [];
    
    % Base Platform (Chassis)
    T = getTransform(robot, config, 'baseY');
    obbs = addOBB(obbs, T * [0;0;0;1], T(1:3, 1:3), [1, 1, 0.1]);
    
    % Main Rod
    T = getTransform(robot, config, 'mainrodlink');
    obbs = addOBB(obbs, T * [0;0;-2.5;1], T(1:3, 1:3), [0.15, 0.15, 2.5]);
    
    % Platform & Guards
    T = getTransform(robot, config, 'platformlink');
    obbs = addOBB(obbs, T * [1.5;0;0;1], T(1:3,1:3), [2, 2, 0.04]);            % Main Flat
    obbs = addOBB(obbs, T * [-0.5;0;0.25;1], T(1:3,1:3), [0.025, 2, 0.25]);    % Guard 2
    obbs = addOBB(obbs, T * [1.5;2;0.25;1], T(1:3,1:3), [2, 0.025, 0.25]);     % Guard 3
    obbs = addOBB(obbs, T * [1.5;-2;0.25;1], T(1:3,1:3), [2, 0.025, 0.25]);    % Guard 4
    
    % Arm 1
    T = getTransform(robot, config, 'arm1link');
    obbs = addOBB(obbs, T * [-1;0;0;1], T(1:3,1:3), [1, 0.1, 0.1]);
    
    % Arm 2
    T = getTransform(robot, config, 'arm2link');
    obbs = addOBB(obbs, T * [-1;0;0;1], T(1:3,1:3), [1, 0.1, 0.1]);
end

% =========================================================================
% HELPER: EXTRACT ENVIRONMENT OBBS
% =========================================================================
function envOBBs = getEnvOBBs(env)
    envOBBs = [];
    for i = 1:length(env)
        obs = env{i};
        T = obs.Pose;
        HalfExtents = [obs.X/2, obs.Y/2, obs.Z/2];
        envOBBs = addOBB(envOBBs, T(1:4, 4), T(1:3, 1:3), HalfExtents);
    end
end

% =========================================================================
% HELPER: ADD OBB TO LIST
% =========================================================================
function obbList = addOBB(obbList, center, axes, halfExtents)
    newOBB.Center = center(1:3);        % 3x1 World position
    newOBB.Axes = axes;                 % 3x3 Rotation matrix (columns = axes)
    newOBB.HalfExtents = reshape(halfExtents, 3, 1); % 3x1 Half-dimensions
    obbList = [obbList, newOBB];
end