function [x,fval,exitFlag,output,MopsoHistory] = mopso_modified_par(ObjFunction, nvars, lb, up, userOptions, axis)
    
    % MOPSO_MODIFIED: Orginial MOPSO modification developed by Mostapha Kalami Heris & Yarpiz 
    % Modified by: R. Albareda Montenegro on 2023.
    % Converted the original script to a function with similar inputs and ouputs as the GAMULTIOBJ.
    % Adapted for the use of a nano-satellite controller calibration. 
    % Introduced consistent stopping criteria considering previous approaches with the GA.
    % Changed some notation with respect the original code. 
    % Objective function musty be a row vector.
    
    
    % Copyright (c) 2015, Mostapha Kalami Heris & Yarpiz (www.yarpiz.com)
    % All rights reserved. Please read the "LICENSE" file for license terms.
    %
    % Project Code: YPEA121
    % Project Title: Multi-Objective Particle Swarm Optimization (MOPSO)
    % Publisher: Yarpiz (www.yarpiz.com)
    % 
    % Developer: Mostapha Kalami Heris (Member of Yarpiz Team)
    % 
    % Cite as:
    % Mostapha Kalami Heris, Multi-Objective PSO in MATLAB (URL: https://yarpiz.com/59/ypea121-mopso), Yarpiz, 2015.
    % 
    % Contact Info: sm.kalami@gmail.com, info@yarpiz.com
    

    %% Problem Definition
    
    VarSize = [1 nvars];   % Size of Decision Variables Matrix
  
 
    %% Extracting UserOptions information

    % Something to check if the inputs are appropiate should be created. This is a temporal solution that should be included in another function. Note that we are omitting the name of the solver inside UserOptions.
    % outputs like ['PlotFcn','PlotObjs','OutputFcn','outputFcnOpsSat_PSO'] ommitted at the moment

    options = userOptions;

    if isfield(options, 'MaxIterations')
       MaxIterations = options.MaxIterations;
    else
        error('MaxIterations field not found. Please check problem.Options');
    end
   
    if isfield(options, 'MaxStallIterations')
        % MaxStallIterations = options.MaxStallIterations;
    else
        error('MaxStallIterations field not found. Please check problem.Options');
    end
    
    if isfield(options, 'MaxTime')
        % MaxTime = options.MaxTime;
    else
        error('MaxTime field not found. Please check problem.Options');
    end

    if isfield(options, 'PersonalLearningCoefficient')
        PersonalLearningCoefficient = options.PersonalLearningCoefficient;
    else
        error('PersonalLearningCoefficient field not found. Please check problem.Options');
    end

    if isfield(options, 'GlobalLearningCoefficient')
        GlobalLearningCoefficient = options.GlobalLearningCoefficient;
    else
        error('GlobalLearningCoefficient field not found. Please check problem.Options');
    end

    if isfield(options, 'SwarmSize')
        SwarmSize = options.SwarmSize;
    else
        error('SwarmSize field not found. Please check problem.Options');
    end

    if isfield(options, 'RepSize')
        RepSize = options.RepSize;
    else
        error('RepSize field not found. Please check problem.Options');
    end

    if isfield(options, 'w')
        w = options.w;
    else
        error('w field not found. Please check problem.Options');
    end

    if isfield(options, 'wdamp')
        wdamp = options.wdamp;
    else
        error('wdamp field not found. Please check problem.Options');
    end

    if isfield(options, 'nGrid')
        nGrid = options.nGrid;
    else
        error('nGrid field not found. Please check problem.Options');
    end

    if isfield(options, 'InflationRate')
        InflationRate = options.InflationRate;
    else
        error('InflationRate field not found. Please check problem.Options');
    end

    if isfield(options, 'LeaderSelectionPressure')
        LeaderSelectionPressure = options.LeaderSelectionPressure;
    else
        error('LeaderSelectionPressure field not found. Please check problem.Options');
    end

    if isfield(options, 'DeletionSelectionPressure')
        DeletionSelectionPressure = options.DeletionSelectionPressure;
    else
        error('DeletionSelectionPressure field not found. Please check problem.Options');
    end

    if isfield(options, 'MutationRate')
        MutationRate = options.MutationRate;
    else
        error('MutationRate field not found. Please check problem.Options');
    end

    if isfield(options, 'FunctionTolerance')
       % FunctionTolerance = options.FunctionTolerance;
    else
        error('FunctionTolerance field not found. Please check problem.Options');
    end
    
    if isfield(options, 'InitialPopulationMatrix') && size(options.InitialPopulationMatrix,1) ~= 0

            if size(options.InitialPopulationMatrix,1) > SwarmSize
                error('Initial Population Matrix is bigger than the swarm. Please check the input');
            elseif any(options.InitialPopulationMatrix(:,:) < lb(:,:),"all") || any(options.InitialPopulationMatrix(:,:) > up(:,:),"all")
                error('Initial Population Matrix does not fulfill the upper and lower bound. Please check the matrix');
            else
                % do nothing
            end
    else
        % do nothing
    end
   
    %% Relabing 
    
    c1 = PersonalLearningCoefficient;     
    c2 = GlobalLearningCoefficient;
    mu = MutationRate;                    
    alpha = InflationRate;
    beta = LeaderSelectionPressure;
    gamma = DeletionSelectionPressure;
    
    %% Initialization

    state.StartTime = tic;
    Spread.mem = [];
    Distance_mean.mem = [];
    Population.obj = [];
    Population.pos = [];
    Repository.obj = [];
    Repository.pos = [];
    empty_particle.Position = [];
    empty_particle.Velocity = [];
    empty_particle.Obj = [];
    empty_particle.Best.Position = [];
    empty_particle.Best.Obj = [];
    empty_particle.IsDominated = [];
    empty_particle.GridIndex = [];
    empty_particle.GridSubIndex = [];
    
    
    pop = repmat(empty_particle, SwarmSize, 1);

    if isfield(options, 'InitialPopulationMatrix')
        for i = 1:size(options.InitialPopulationMatrix,1)
            pop(i).Position = options.InitialPopulationMatrix(i,:);
        end
        for i = (size(options.InitialPopulationMatrix,1)+1):SwarmSize
            pop(i).Position = unifrnd(lb, up, VarSize);
        end
    else
        for i = 1:SwarmSize
        % Random number following uniform distribution between lb and up with size = VarSize
        pop(i).Position = unifrnd(lb, up, VarSize);
        end
    end
    
    parfor i=1:SwarmSize
        % Initial nule velocity
        pop(i).Velocity = zeros(VarSize);
        % Initial objectives values for the swarm
        pop(i).Obj = ObjFunction(pop(i).Position);

        % Update Personal Best
        pop(i).Best.Position = pop(i).Position;    
        pop(i).Best.Obj = pop(i).Obj;              
    end
    
    % Determine Domination
    % pop = DetermineDomination(pop);
    pop2 = checkDomination(reshape([pop.Obj], [], SwarmSize)');
        for r = 1:SwarmSize
            pop(r).IsDominated = pop2(r);
        end
    
    rep = pop(~[pop.IsDominated]);                 % The repository is filled with the non-dominated population.
    
    Grid = CreateGrid(rep, nGrid, alpha);          % Creating the grid for the repository
    
    for i = 1:numel(rep)
        rep(i) = FindGridIndex(rep(i), Grid);      % Assigning Grid Index to each repository element
    end
    
    % Some further initializations
     
     obj_number = numel(pop(1).Obj);
     Repository_aux_obj = zeros(RepSize,obj_number);
     Repository_aux_pos = zeros(RepSize,nvars);
     Population.obj(:,:,1) = reshape([pop.Obj], obj_number, [])';
     for j = 1:SwarmSize
            Population.pos(j,:,1) = pop(j).Position;
     end
    Repository_aux_obj(1:numel(rep),:) = reshape([rep.Obj], obj_number, [])'; 
    Repository.obj(:,:,1) = Repository_aux_obj;
        for k = 1:numel(rep)
            Repository_aux_pos(k,:) = rep(k).Position; 
        end
    Repository.pos(:,:,1) = Repository_aux_pos;
    
    %% MOPSO Main Loop
    
   for it = 1:MaxIterations
    state.iteration = it;
    rep_Old = rep;
    
        % NUEVO: Calcular la probabilidad de mutación FUERA del parfor 
        % para asegurar independencia entre workers
        pm = (1-(it-1)/(MaxIterations-1))^(1/mu);
        
        % CAMBIO A PARFOR
        parfor i=1:SwarmSize
            
            leader = SelectLeader(rep, beta);
            
            pop(i).Velocity = w*pop(i).Velocity ...
                +c1*rand(VarSize).*(pop(i).Best.Position-pop(i).Position) ...
                +c2*rand(VarSize).*(leader.Position-pop(i).Position);
            
            pop(i).Position = pop(i).Position + pop(i).Velocity;
            pop(i).Position = max(pop(i).Position, lb);
            pop(i).Position = min(pop(i).Position, up);
            
            pop(i).Obj = ObjFunction(pop(i).Position);
            
            % Apply Mutation
            if rand<pm
                % Usamos empty_particle para garantizar compatibilidad estructural
                NewSol = empty_particle; 
                NewSol.Position = Mutate(pop(i).Position, pm, lb, up);
                NewSol.Obj = ObjFunction(NewSol.Position);
                
                if Dominates(NewSol, pop(i))
                    pop(i).Position = NewSol.Position;
                    pop(i).Obj = NewSol.Obj;
                elseif Dominates(pop(i), NewSol)
                    % Do Nothing
                else
                    if rand<0.5
                        pop(i).Position = NewSol.Position;
                        pop(i).Obj = NewSol.Obj;
                    end
                end
            end
            
            % Actualization of best position
            if Dominates(pop(i), pop(i).Best)
                pop(i).Best.Position = pop(i).Position;
                pop(i).Best.Obj = pop(i).Obj;
            elseif Dominates(pop(i).Best, pop(i))
                % Do Nothing
            else
                if rand<0.5
                    pop(i).Best.Position = pop(i).Position;
                    pop(i).Best.Obj = pop(i).Obj;
                end
            end
        end
        
        % Calculate non-dominated particles
        %  pop = DetermineDomination(pop);
        pop2 = checkDomination(reshape([pop.Obj], [], SwarmSize)');
        for r = 1:SwarmSize
            pop(r).IsDominated = pop2(r);
        end

        state.population = pop;
        
        % Add Non-Dominated Particles to REPOSITORY
        rep = [rep
             pop(~[pop.IsDominated])]; %#ok
        
        % Determine Domination of New Repository Members
        % rep = DetermineDomination(rep);
        rep2 = checkDomination(reshape([rep.Obj], obj_number, [])');

        for r = 1:numel(rep)
            rep(r).IsDominated = rep2(r);
        end
        
        % Keep only Non-Dominated Members in the Repository
        rep = rep(~[rep.IsDominated]);
        
        % Update Grid
        Grid = CreateGrid(rep, nGrid, alpha);
    
        % Update Grid Indices
        for i = 1:numel(rep)
            rep(i) = FindGridIndex(rep(i), Grid);
        end
        
        % Check if Repository is Full
        if numel(rep)>RepSize
            
            Extra = numel(rep)-RepSize;
            for e = 1:Extra
                rep = DeleteOneRepMember(rep, gamma);
            end
            
        end

        % Store iteration data
        Population.obj(:,:,it+1) = reshape([pop.Obj], obj_number, [])';
        for j = 1:SwarmSize
            Population.pos(j,:,it+1) = pop(j).Position;
        end
        Repository_aux_obj(1:numel(rep),:) = reshape([rep.Obj], obj_number, [])'; 
        Repository.obj(:,:,it+1) = Repository_aux_obj;
        for k = 1:numel(rep)
            Repository_aux_pos(k,:) = rep(k).Position; 
        end
        Repository.pos(:,:,it+1) = Repository_aux_pos;


        % State Update
        state.repository = rep;
        state.inertia = w;
        
        % Plot Objs
        fig = figure(1);
        PlotObjs(pop, rep);
        % pause(0.01);
                
        % Damping Inertia Weight
        w = w*wdamp;
        
        % Stopping criteria related operations

        Distance = distancecrowdingCustom_modified(reshape([rep.Obj], obj_number, [])); 
        [state.distance_mean, state.Spread] = distanceAndSpread_modified(Distance,reshape([rep.Obj], obj_number, []),reshape([rep_Old.Obj], obj_number, []));
        Spread.mem(it,1) = state.Spread; state.Spread = Spread.mem;
        Distance_mean.mem(it,1) = state.distance_mean; state.distance_mean = Distance_mean.mem;
        
        
        % Show Iteration Information
      
        fprintf('\n                                          Average            Average\n');
        fprintf('   Iteration   Rep Members   Func-count   Pareto distance    Pareto spread\n');
        disp([ '       ' num2str(it) '           ' num2str(numel(rep))...
             '          ' num2str(SwarmSize*it)...
             '           ' num2str(state.distance_mean(end)) '        ' ...
             num2str(state.Spread(end,:))]) 

        % Check to see if any stopping criteria has been met

        [state,exitFlag,reasonToStop] = gamultiobjConverged_modified(options,state);

    end

%% OUTPUTS


x = Repository.pos(1:numel(rep),:,end);
fval = reshape([rep.Obj], obj_number, [])';

output.iterations = it;
output.funccount = SwarmSize*it; 
output.message = reasonToStop;

output.averagedistance = state.distance_mean(end,1);
output.spread = state.Spread(end,1);
output.population = Population.pos(:,:,end);
output.scores = reshape([pop.Obj], [], SwarmSize)';

MopsoHistory.objectives = Population.obj;
MopsoHistory.positions = Population.pos;
MopsoHistory.rep_objectives = Repository.obj;
MopsoHistory.rep_positions = Repository.pos;
MopsoHistory.spread = state.Spread;
MopsoHistory.averageDistance = state.distance_mean;

end


% Stopping criteria
function [state,exitFlag,reasonToStop] = gamultiobjConverged_modified(options,state)
    %   gamultiobjConverged Check to see if any of the stopping criteria have been met.
    
    %   Reference: Unknown. Modified by Ramon Albareda Montenegro on 2023.
    
    %   Copyright 2007-2015 The MathWorks, Inc.
    

    It = state.iteration;
    
    
    % Window used to get best fval
     Window = options.MaxStallIterations + 1;
     spreadChange = Inf;
     % Compute change in fval and individuals in last 'Window' generations
     if It > Window
         if size(state.Spread,2) > 1
            Spread =  mean(state.Spread((It - Window):end,:),2);
         else
            Spread = state.Spread((It - Window):end);
         end
         meanSpread = mean(Spread);
         spreadChange = mean(abs(Spread(1:end-1) - Spread(2:end)));
     end
    
    reasonToStop = '';
    exitFlag = [];
    if(state.iteration >= options.MaxIterations)
        reasonToStop = sprintf('Optimization terminated: maximum number of iterations exceeded.');
        exitFlag = 0;
    elseif toc(state.StartTime) > options.MaxTime
        reasonToStop = sprintf('Optimization terminated: time limit exceeded.');
        exitFlag = -5;
     elseif spreadChange <= options.FunctionTolerance && meanSpread >= Spread(end)
         reasonToStop = sprintf('Optimization terminated: average change in the spread of Pareto solutions less than options.FunctionTolerance.');
         exitFlag = 1;
    end
    
    if ~isempty(reasonToStop)
        fprintf('%s\n',reasonToStop);
        return;
    end
end


function [distance_mean, spread] = distanceAndSpread_modified(Distance,score,score_old)
    %distanceAndSpread Calculate average distance and spread of a population
    
    %   Reference: Unknown. Modify by Ramon Albareda Montenegro on 2023.
    
    %   Copyright 2007-2019 The MathWorks, Inc.

    score = unique(score','rows','stable');
    score_old = unique(score_old','rows','stable');

    % Get individual and their distance measure from first front
    distance = Distance;
    % Remove infinite distances
    distance = distance(isfinite(distance));
    if ~isempty(distance)
        num_distance = length(distance);
        distance_mean = sum(distance)/num_distance;
        sum_diff = norm(distance - distance_mean);
    else
        distance_mean = 0;
        sum_diff = 0; % All solutions are at extreme
    end
    
    save("SD","sum_diff")

    [~,index] = min(score,[],1);
    extremeParetoSol_new = score(index,:);
    
    [~,index] = min(score_old,[],1);
    extremeParetoSol_old = score_old(index,:);
    
    % Calculate average distance between extreme solution
    extremeParetoDistance = 0;
    for i = 1:size(extremeParetoSol_new,1)
        extremeParetoDistance = extremeParetoDistance + norm((extremeParetoSol_old(i,:) - extremeParetoSol_new(i,:)));
    end
    
    if ~isfinite(extremeParetoDistance)
       extremeParetoDistance = 0; 
    end
    % extremeParetoDistance
    save("EPD","extremeParetoDistance")

    % Calculate spread of the non-dominated front
    if size(extremeParetoSol_new,2) > 1 && (extremeParetoDistance > 0 ...
            || sum_diff > 0)
        spread = (extremeParetoDistance + sum_diff)/ ...
            (extremeParetoDistance + length(distance)*distance_mean);
    else
        spread =  extremeParetoDistance;
    end
end

function crowdingDistance = distancecrowdingCustom_modified(score,~)
    %   DISTANCECROWDING Assign local crowding distance to each individual
    %   CROWDINGDISTANCE = DISTANCECROWDING(POP,SCORE,OPTIONS,SPACE) Calculates
    %   crowding distance for each individuals on a non-dominated front.
    %
    %   Example:
    %   Create an options structure using DISTANCECROWDING as the distance
    %   function in decision variable space
    %     options = optimoptions('gamultiobj','DistanceMeasureFcn',{@distancecrowding,'genotype'}); 
    
    %   Reference: Kalyanmoy Deb, "Multi-Objective Optimization using
    %   Evolutionary Algorithms", John Wiley & Sons ISBN 047187339, pg: 245 -
    %   253
    
    %   Copyright 2007-2018 The MathWorks, Inc.
    %   Modified by: Ramon Albareda Montengro. Adapted to just work just in function space. 
    
    y = unique(score','rows','stable');   % avoid repeated elementsç
    popSize = size(y,1);
    numData = size(y,2);
    crowdingDistance = zeros(popSize,1);
    
    for m = 1:numData
        data = y(:,m);
        % Normalize values before computing distance
        minData = min(data);
        maxData = max(data);
        normData = maxData - minData;
        data = data./normData;
        [~,index] = sort(data);
        if popSize > 1
            % First & last members do not have 2 neighbourhoods
            crowdingDistance(index(1)) = crowdingDistance(index(1)) + ...
                data(index(2)) - data(index(1));
            crowdingDistance(index(end)) = crowdingDistance(index(end)) + ...
                data(index(end)) - data(index(end-1));
            % Distance measure of remaining members
            for i = 2:popSize-1
                crowdingDistance(index(i)) = crowdingDistance(index(i)) + ...
                    (data(index(i+1)) - data(index(i-1)))/2;
            end
        else
            crowdingDistance([index(1) index(end)]) = Inf;
        end
    end
    % Mean distanceCrowding over all numData
    crowdingDistance = crowdingDistance./numData;
    
    % The best and worst individuals are at the extremes of Pareto front and
    % they are assigned Inf distance measure.
    scoreNumData = size(y,2);
    for m = 1:scoreNumData
        data = y(:,m);
        [~,index] = sort(data);
        crowdingDistance(index(1)) = Inf;
    end
end

% The following functions have been extracted from the vectorized MOPSO version implemented by Víctor Martínez.
% URL: https://es.mathworks.com/matlabcentral/fileexchange/62074-multi-objective-particle-swarm-optimization-mopso
% Copyright (c) 2017, Víctor Martínez All rights reserved.
% Both functions allow a much faster domination calculation than Yarpiz approach

% Function to determine domination in a faster way.
function dom_vector = checkDomination(fitness)
    Np = size(fitness,1);
    dom_vector = zeros(Np,1);
    all_perm = nchoosek(1:Np,2);    % Possible permutations
    all_perm = [all_perm; [all_perm(:,2) all_perm(:,1)]];
    
    d = dominates(fitness(all_perm(:,1),:),fitness(all_perm(:,2),:));
    dominated_particles = unique(all_perm(d==1,2));
    dom_vector(dominated_particles) = 1;
end

% Function that returns 1 if x dominates y and 0 otherwise
function d = dominates(x,y)
    d = all(x<=y,2) & any(x<y,2);
end

