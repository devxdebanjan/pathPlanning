% File: robobodyRRT.m
function robobodyRRT()
    clc; 
    close all;
    
    % ---------------------------------------------------------------------
    % ROBOT BUILD 
    % ---------------------------------------------------------------------
    robot = rigidBodyTree('DataFormat','column');
    baseXBody = rigidBody('baseX');
    baseXJoint = rigidBodyJoint('baseXJoint', 'prismatic');
    baseXJoint.JointAxis = [1 0 0]; 
    baseXBody.Joint = baseXJoint;
    addBody(robot, baseXBody, 'base');
    
    baseYBody = rigidBody('baseY');
    baseYJoint = rigidBodyJoint('baseYJoint', 'prismatic');
    baseYJoint.JointAxis = [0 1 0]; 
    baseYBody.Joint = baseYJoint;
    addBody(robot, baseYBody, 'baseX');
    
    basePlatform = rigidBody('baseplatform');
    baseJoint = rigidBodyJoint('basejoint', 'fixed'); 
    setFixedTransform(baseJoint, [0 0 0.2 0],'dh'); 
    
    chassisColl = collisionBox(2, 2, 0.2); 
    chassisColl.Pose = trvec2tform([0 0 0]); 
    addCollision(basePlatform, chassisColl, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.5);
    
    wheelRad = 0.2; wheelWidth = 0.1;
    wheelRot = eul2tform([0 0 pi/2]); 
    locs = [ 0.8 1.05 0.0;   -0.8  1.05 0.0; 
             0.8 -1.05 0.0;  -0.8 -1.05 0.0];  
    for i = 1:4
        wheel = collisionCylinder(wheelRad, wheelWidth);
        wheel.Pose = trvec2tform(locs(i,:)) * wheelRot;
        addCollision(basePlatform, wheel, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.5);
    end
    basePlatform.Joint = baseJoint;
    addBody(robot, basePlatform, 'baseY'); 
    
    mainrod = rigidBody('mainrodlink');
    mainrodjoint = rigidBodyJoint('mainrodjoint');
    setFixedTransform(mainrodjoint, [0 0 5 0],'dh'); 
    mainrodcoll = collisionBox(0.3,0.3,5.0);
    mainrodcoll.Pose = trvec2tform([0 0 -2.5]); 
    addCollision(mainrod, mainrodcoll, 'FaceColor', [0 1 1], 'FaceAlpha', 0.5)
    mainrod.Joint = mainrodjoint;
    addBody(robot, mainrod, 'baseplatform');
    
    platformbody = rigidBody('platformlink');
    platformjoint = rigidBodyJoint('platformjoint','prismatic');
    platformbody.Joint = platformjoint;
    platformcoll = collisionBox(4, 4, 0.08);
    platformcoll.Pose = trvec2tform([1.5 0 0]);
    addCollision(platformbody, platformcoll,'FaceColor', [1 1 0], 'FaceAlpha', 0.5);
    
    wall_h = 0.5; wall_t = 0.05; platform_offset = [1.5 0 0];
    guard2 = collisionBox(wall_t, 4, wall_h); guard2.Pose = trvec2tform(platform_offset + [-2 0 wall_h/2]);
    guard3 = collisionBox(4, wall_t, wall_h); guard3.Pose = trvec2tform(platform_offset + [0 2 wall_h/2]);
    guard4 = collisionBox(4, wall_t, wall_h); guard4.Pose = trvec2tform(platform_offset + [0 -2 wall_h/2]);
    addCollision(platformbody, guard2, 'FaceColor', [1 1 0], 'FaceAlpha', 0.5);
    addCollision(platformbody, guard3, 'FaceColor', [1 1 0], 'FaceAlpha', 0.5);
    addCollision(platformbody, guard4, 'FaceColor', [1 1 0], 'FaceAlpha', 0.5);
    
    setFixedTransform(platformjoint, [0 0 0 0],'dh');
    platformjoint.JointAxis = [0 0 1];
    addBody(robot, platformbody, 'baseplatform'); 
    
    armtransbody = rigidBody('armtranslink');
    armtransjoint = rigidBodyJoint('armtransjoint','prismatic');
    armtransbody.Joint = armtransjoint;
    setFixedTransform(armtransjoint,[0 0 0 0],'dh');
    armtransjoint.JointAxis=[0 0 1];
    addBody(robot, armtransbody, 'mainrodlink');
    
    arm1body = rigidBody('arm1link');
    arm1joint = rigidBodyJoint('arm1joint','revolute');
    setFixedTransform(arm1joint,[2 0 0 0],'dh');
    arm1coll = collisionBox(2, 0.2, 0.2);
    arm1coll.Pose = trvec2tform([-1 0 0]);
    addCollision(arm1body, arm1coll,'FaceColor', [1 0 0], 'FaceAlpha', 0.5);
    arm1joint.JointAxis = [0 0 1];
    arm1body.Joint = arm1joint;
    addBody(robot, arm1body, 'armtranslink');
    
    arm2body = rigidBody('arm2link');
    arm2joint = rigidBodyJoint('arm2joint','revolute');
    arm2coll = collisionBox(2, 0.2, 0.2);
    arm2coll.Pose = trvec2tform([-1 0 0]);
    addCollision(arm2body, arm2coll, 'FaceColor', [0 0 1], 'FaceAlpha', 0.5);
    setFixedTransform(arm2joint,[2 0 0 0],'dh');
    arm2joint.JointAxis = [0 0 1];
    arm2body.Joint = arm2joint;
    addBody(robot, arm2body, 'arm1link');
    
    % ---------------------------------------------------------------------
    % ENVIRONMENT BUILD (Obstacles)
    % ---------------------------------------------------------------------
    env = cell(1, 3);
    
    % Obstacle 1: Shifted to X=4.5 so the robot's platform doesn't start inside it.
    obs1 = collisionBox(2, 6, 2);
    obs1.Pose = trvec2tform([4.5, 0, 1]); 
    env{1} = obs1;
    
    % Obstacle 2
    obs2 = collisionBox(2, 2, 6);
    obs2.Pose = trvec2tform([-4, 2, 3]);
    env{2} = obs2;
    
    % Obstacle 3
    obs3 = collisionBox(4, 2, 2);
    obs3.Pose = trvec2tform([1, -5, 1]);
    env{3} = obs3;

    % ---------------------------------------------------------------------
    % FIGURE & UI SETUP
    % ---------------------------------------------------------------------
    fig = figure('Name', 'Continuous Robot Control', 'Position', [100 100 900 700]);
    ax = axes('Parent', fig, 'Position', [0.1, 0.35, 0.8, 0.6]);
    
    % Render initial 0-state with obstacles
    initial_config = [0; 0; 2; -0.2; 0; 0.5];
    show(robot, initial_config, 'Parent', ax, 'PreservePlot', false, 'Collisions', 'on', 'Frames', 'off');
    hold(ax, 'on');
    for i = 1:length(env)
        show(env{i}, 'Parent', ax);
    end
    hold(ax, 'off');
    
    axis(ax, 'manual'); axis(ax, 'equal');
    xlim(ax, [-12 12]); ylim(ax, [-12 12]); zlim(ax, [0 6]);
    view(ax, 3); rotate3d(ax,'on'); grid(ax, 'on');
    
    % Setup Input Boxes
    labels = {'Base X [-12, 12]:', 'Base Y [-12, 12]:', 'Platform Prismatic [0, 4]:', ...
              'Arm1 Prismatic [-4, -0.2]:', 'Arm1 Revolute [-1.57, 1.57]:', 'Arm2 Revolute [-3.14, 3.14]:'};
    y_pos = [0.26, 0.22, 0.18, 0.14, 0.10, 0.06];
    
    editBoxes = cell(6, 1);
    for i = 1:6
        uicontrol('Style','text', 'Units','normalized', 'Position',[0.05 y_pos(i) 0.2 0.03], ...
            'String',labels{i}, 'HorizontalAlignment', 'right');
        editBoxes{i} = uicontrol('Style','edit', 'Units','normalized', 'Position',[0.27 y_pos(i) 0.1 0.03], ...
            'String', num2str(initial_config(i)));
    end
    
    % Start Button
    uicontrol('Style','pushbutton', 'Units','normalized', 'Position',[0.5 0.12 0.2 0.08], ...
        'String','Plan & Execute (RRT*)', 'FontSize', 12, 'Callback', @executeRRTStar);

    % ---------------------------------------------------------------------
    % MAIN EXECUTION CALLBACK
    % ---------------------------------------------------------------------
    function executeRRTStar(~, ~)
        goals = zeros(6, 1);
        for k = 1:6
            val = str2double(editBoxes{k}.String);
            if isnan(val)
                errordlg('Invalid numerical input provided.'); return;
            end
            goals(k) = val;
        end
        
        limits = [-12 12; -12 12; 0 4; -4 -0.2; -pi/2 pi/2; -pi pi];
        for k = 1:6
            if goals(k) < limits(k, 1) || goals(k) > limits(k, 2)
                errordlg(sprintf('Input out of bounds! Parameter %d value %.2f is outside limits [%.2f, %.2f]', ...
                    k, goals(k), limits(k,1), limits(k,2))); return;
            end
        end
        
        % Check if goal configuration is in collision before planning
        if checkCollisionExternal(goals, robot, env)
            errordlg('Goal configuration is in collision with an obstacle! Please choose a different goal.', ...
                'Goal In Collision');
            return;
        end
        
        %startXY = [0, 0];
        startXY = [initial_config(1), initial_config(2)];
        goalXY = [goals(1), goals(2)];
        
        maxNodes = 2000;
        stepSize = 0.5;
        searchRadius = 1.5; 
        goalThresh = 0.5; % Increased slightly for easier goal snapping
        
        nodes = [startXY(1), startXY(2), 0, 0]; 
        
        % -----------------------------------------------------------------
        % 2D COLLISION-FREE SPACE VISUALIZER
        % -----------------------------------------------------------------
        fig2D = figure('Name', 'RRT* 2D Path Planning', 'Position', [150 150 600 600]);
        ax2D = axes('Parent', fig2D); hold(ax2D, 'on'); grid(ax2D, 'on');
        xlim(ax2D, [-12 12]); ylim(ax2D, [-12 12]);
        
        % Plot Obstacle Footprints (Shifted Obs1 to match 3D environment)
        rectangle('Position', [4.5-1, 0-3, 2, 6], 'FaceColor', [1 0 0 0.2], 'EdgeColor', 'r');   % Obs1
        rectangle('Position', [-4-1, 2-1, 2, 2], 'FaceColor', [1 0 0 0.2], 'EdgeColor', 'r');  % Obs2
        rectangle('Position', [1-2, -5-1, 4, 2], 'FaceColor', [1 0 0 0.2], 'EdgeColor', 'r');  % Obs3
        
        plot(ax2D, startXY(1), startXY(2), 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');
        plot(ax2D, goalXY(1), goalXY(2), 'k*', 'MarkerSize', 10, 'LineWidth', 2);
        title('RRT* Mapping Collision-Free Space... (Red box = Obstacle)');
        
        pathFound = false;
        goalNodeIdx = -1;
        
        % -----------------------------------------------------------------
        % RRT* LOOP
        % -----------------------------------------------------------------
        for iter = 1:maxNodes
            if rand < 0.2 % 20% Goal bias to speed up pathfinding
                q_rand = goalXY;
            else
                q_rand = [rand*16-8, rand*16-8]; 
            end
            
            distances = vecnorm(nodes(:, 1:2) - q_rand, 2, 2);
            [~, nearestIdx] = min(distances);
            q_near = nodes(nearestIdx, 1:2);
            
            dir = q_rand - q_near;
            distToRand = norm(dir);
            if distToRand > stepSize
                q_new = q_near + (dir/distToRand) * stepSize;
            else
                q_new = q_rand;
            end
            
            % Build full 6DOF config to test collision at q_new
            distTotal = norm(goalXY - startXY);
            distCurrent = norm(q_new - startXY);
            fraction = min(1, distCurrent / (distTotal + 1e-5));
            test_config = initial_config + fraction * (goals - initial_config);
            test_config(1:2) = q_new'; 
            
            % Check collision using our external file
            if checkCollisionExternal(test_config, robot, env)
                plot(ax2D, q_new(1), q_new(2), '.r'); 
                drawnow;
                continue; 
            end
            
            % Rewiring logic
            distsToNew = vecnorm(nodes(:, 1:2) - q_new, 2, 2);
            nearIndices = find(distsToNew <= searchRadius);
            
            minCost = nodes(nearestIdx, 4) + norm(q_new - q_near);
            bestParentIdx = nearestIdx;
            
            for j = 1:length(nearIndices)
                nIdx = nearIndices(j);
                potentialCost = nodes(nIdx, 4) + distsToNew(nIdx);
                if potentialCost < minCost
                    minCost = potentialCost;
                    bestParentIdx = nIdx;
                end
            end
            
            newNodeIdx = size(nodes, 1) + 1;
            nodes(newNodeIdx, :) = [q_new(1), q_new(2), bestParentIdx, minCost];
            
            parentXY = nodes(bestParentIdx, 1:2);
            plot(ax2D, [parentXY(1), q_new(1)], [parentXY(2), q_new(2)], 'g-');
            plot(ax2D, q_new(1), q_new(2), '.g');
            drawnow;
            
            % Prevent Cycles during Rewiring
            for j = 1:length(nearIndices)
                nIdx = nearIndices(j);
                if nIdx ~= bestParentIdx
                    rewiredCost = minCost + distsToNew(nIdx);
                    if rewiredCost < nodes(nIdx, 4)
                        nodes(nIdx, 3) = newNodeIdx; 
                        nodes(nIdx, 4) = rewiredCost; 
                    end
                end
            end
            
            if norm(q_new - goalXY) <= goalThresh
                pathFound = true;
                goalNodeIdx = newNodeIdx;
                break;
            end
        end
        
        if ~pathFound
            close(fig2D);
            errordlg('RRT* failed to find a path. The goal might be inside an obstacle.');
            return;
        end
        
        % -----------------------------------------------------------------
        % PATH RECONSTRUCTION (With Infinite-Loop Protection)
        % -----------------------------------------------------------------
        currIdx = goalNodeIdx;
        path2D = [];
        visited = false(size(nodes, 1), 1);
        
        while currIdx ~= 0
            if visited(currIdx)
                disp('Cycle detected in path reconstruction. Breaking to prevent crash.');
                break;
            end
            visited(currIdx) = true;
            path2D = [nodes(currIdx, 1:2); path2D]; %#ok<AGROW> 
            currIdx = nodes(currIdx, 3);
        end
        
        plot(ax2D, path2D(:,1), path2D(:,2), 'k-', 'LineWidth', 3);
        title('Path Found! Preparing execution...');
        drawnow;
        % pause(1.5);
        close(fig2D);
        
        % -----------------------------------------------------------------
        % ANIMATE IN 3D
        % -----------------------------------------------------------------
        numSteps = size(path2D, 1);
        [az, el] = view(ax); 
        
        for i = 1:numSteps
            frac = (i - 1) / max(1, numSteps - 1);
            anim_config = initial_config + frac * (goals - initial_config);
            anim_config(1:2) = path2D(i, :)';
            
            show(robot, anim_config, 'Parent', ax, 'PreservePlot', false, 'Collisions', 'on', 'Frames', 'off');
            
            hold(ax, 'on');
            for obs_idx = 1:length(env)
                show(env{obs_idx}, 'Parent', ax);
            end
            hold(ax, 'off');
            
            axis(ax, 'manual'); axis(ax, 'equal');
            xlim(ax, [-15 15]); ylim(ax, [-15 15]); zlim(ax, [0 6]);
            view(ax, az, el);
            drawnow;
        end
        
        disp('Navigation Complete!');
        initial_config=goals;
    end
end