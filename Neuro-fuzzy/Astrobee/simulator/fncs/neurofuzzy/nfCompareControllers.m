function nfCompareControllers(r_T_deg, initFcn)
% NFCOMPARECONTROLLERS  Run the SAME target with PID, your existing Fuzzy,
% and the new Neuro-Fuzzy, then print metrics and plot comparisons.
%
% Inputs:
%   r_T_deg : 1x3 target Euler angles [yaw pitch roll] in degrees (def [20 60 50])
%   initFcn : init handle (default auto-detect, prefers fncInitOP)

    if nargin < 1 || isempty(r_T_deg), r_T_deg = [20 60 50]; end
    if nargin < 2 || isempty(initFcn)
        if exist('fncInitOP','file') == 2, initFcn = @fncInitOP;
        else,                              initFcn = @fncInit;   end
    end

    controllers = {'pid', 'fuzzy', 'neurofuzzy'};
    nC = numel(controllers);
    results = struct();

    % --- load the 3 trained neuro-fuzzy models ---
    nfModels = cell(1,3);
    for ax = 1:3
        f = fullfile('inputs','neurofuzzy', sprintf('nf_model_axis%d.mat', ax));
        if exist(f,'file') ~= 2
            error('Missing %s. Train all 3 axes first.', f);
        end
        Sload = load(f, 'model');
        nfModels{ax} = Sload.model;
    end

    % --- run each controller on the same target ---
    for k = 1:nC
        fprintf('\n>>> Running %s ...\n', controllers{k});
        CONST = initFcn();
        CONST.State.r_T = deg2rad(r_T_deg);
        CONST.State.q_T = eul2quat(deg2rad([r_T_deg(3) r_T_deg(2) r_T_deg(1)]), 'ZYX');
        CONST.Control.Config     = controllers{k};
        CONST.Integration.Method = 'rk4';
        CONST.Control.NeuroFuzzy.model = nfModels;   % attach models

        CONST = fcnDynamicsAstroBee(CONST);

        results.(controllers{k}).t   = CONST.Time.Total;
        results.(controllers{k}).err = CONST.CurrentState.error;
        results.(controllers{k}).tau = CONST.CurrentState.c_p;
    end

    % --- metrics ---
    fprintf('\n========== METRICS (target [%g %g %g] deg) ==========\n', r_T_deg);
    for ax = 1:3
        fprintf('--- Axis %d ---\n', ax);
        m = struct();
        for k = 1:nC
            name = controllers{k};
            e   = results.(name).err(:, ax);
            t   = results.(name).t;
            tau = results.(name).tau(:, ax);
            m.(name).rmse   = sqrt(mean(e.^2));
            m.(name).itae   = trapz(t, t .* abs(e));
            m.(name).iae    = trapz(t, abs(e));
            m.(name).sse    = abs(e(end));
            m.(name).effort = trapz(t, tau.^2);
        end
        results.metrics(ax) = m;
        fprintf('%-10s | %-10s | %-10s | %-10s\n', 'Metric','PID','Fuzzy','NeuroFuzzy');
        fprintf('%s\n', repmat('-',1,50));
        fprintf('%-10s | %.6f | %.6f | %.6f\n','RMSE',  m.pid.rmse,  m.fuzzy.rmse,  m.neurofuzzy.rmse);
        fprintf('%-10s | %.6f | %.6f | %.6f\n','ITAE',  m.pid.itae,  m.fuzzy.itae,  m.neurofuzzy.itae);
        fprintf('%-10s | %.6f | %.6f | %.6f\n','IAE',   m.pid.iae,   m.fuzzy.iae,   m.neurofuzzy.iae);
        fprintf('%-10s | %.6f | %.6f | %.6f\n','SSerr', m.pid.sse,   m.fuzzy.sse,   m.neurofuzzy.sse);
        fprintf('%-10s | %.6f | %.6f | %.6f\n','Effort',m.pid.effort,m.fuzzy.effort,m.neurofuzzy.effort);
        fprintf('\n');
    end

    axNames = {'X (Roll)','Y (Pitch)','Z (Yaw)'};
    colors  = {[0 0.4 0.8], [0.85 0.2 0.2], [0 0.6 0.2]};
    styles  = {'-', '--', '-.'};

    % --- error vs time ---
    figure('Name','Quaternion error vs time','Position',[80 80 900 700]);
    for ax = 1:3
        subplot(3,1,ax);
        for k = 1:nC
            n = controllers{k};
            plot(results.(n).t, results.(n).err(:,ax), 'Color',colors{k}, ...
                'LineStyle',styles{k},'LineWidth',1.6); hold on;
        end
        xlabel('Time [s]'); ylabel(sprintf('Error %s',axNames{ax}));
        grid on; legend(controllers,'Location','northeast');
        title(sprintf('Quaternion error - axis %d',ax));
    end

    % --- torque vs time ---
    figure('Name','Control torque vs time','Position',[80 80 900 700]);
    for ax = 1:3
        subplot(3,1,ax);
        for k = 1:nC
            n = controllers{k};
            plot(results.(n).t, results.(n).tau(:,ax), 'Color',colors{k}, ...
                'LineStyle',styles{k},'LineWidth',1.4); hold on;
        end
        xlabel('Time [s]'); ylabel(sprintf('Torque %s [N*m]',axNames{ax}));
        grid on; legend(controllers,'Location','northeast');
        title(sprintf('Control torque - axis %d',ax));
    end

    % --- RMSE bar chart ---
    figure('Name','RMSE comparison');
    rmse_mat = zeros(3,nC);
    for ax=1:3, for k=1:nC, rmse_mat(ax,k)=results.metrics(ax).(controllers{k}).rmse; end, end
    bar(rmse_mat); set(gca,'XTickLabel',axNames);
    legend(controllers,'Location','northeast'); ylabel('RMSE'); grid on;
    title('RMSE per axis (lower = better)');

    % --- ITAE bar chart ---
    figure('Name','ITAE comparison');
    itae_mat = zeros(3,nC);
    for ax=1:3, for k=1:nC, itae_mat(ax,k)=results.metrics(ax).(controllers{k}).itae; end, end
    bar(itae_mat); set(gca,'XTickLabel',axNames);
    legend(controllers,'Location','northeast'); ylabel('ITAE'); grid on;
    title('ITAE per axis (lower = better)');

    save(fullfile('inputs','neurofuzzy','nf_comparison_results.mat'),'results');
    fprintf('Comparison complete. Results saved.\n');
end
