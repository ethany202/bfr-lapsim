function Lap_Sim_Sweep_UIv12()
% Lap_Sim_Sweep_UI - Interactive wrapper for the Lap_Sim_Optimized_func
% This UI allows the user to set baseline vehicle parameters, run a single
% lap simulation, or run 1D/2D parameter sweeps using tabbed visualizations.

% V1.1 - fixed skidpad sim to be ss not start at V=0
% V1.2 - added eff score to enduro score
% V1.3 - got rid of gps data entirely for mapmaking - not perfect but much
% better x vs V correltaion

    % ---------------------------------------------------------------------
    % Create the Main UI Figure
    % ---------------------------------------------------------------------
    fig = uifigure('Name', 'BFR Lap Sim V1.2', 'Position', [100, 100, 1100, 600]);
    
    % Create Layout Grid (1 row, 2 columns for Controls and Plot)
    gl = uigridlayout(fig, [1, 2]);
    gl.ColumnWidth = {340, '1x'}; 
    
    % ---------------------------------------------------------------------
    % Left Panel: Tab Group Setup
    % ---------------------------------------------------------------------
    leftTabGroup = uitabgroup(gl);
    
    % --- Left TAB 1: Baseline & Single Run ---
    tabBaseline = uitab(leftTabGroup, 'Title', 'Baseline Params');
    % Force the panel to fill the tab using a 1x1 grid layout
    glBaseTab = uigridlayout(tabBaseline, [1 1], 'Padding', [0 0 0 0]);
    pnlBaseline = uipanel(glBaseTab, 'BorderType', 'none', 'Scrollable', 'off');
    
    % --- Left TAB 2: Sweep Settings ---
    tabSweeps = uitab(leftTabGroup, 'Title', 'Sweep Settings');
    % Force the panel to fill the tab using a 1x1 grid layout
    glSweepTab = uigridlayout(tabSweeps, [1 1], 'Padding', [0 0 0 0]);
    pnlSweeps = uipanel(glSweepTab, 'BorderType', 'none', 'Scrollable', 'on');
    
    % =====================================================================
    % BASELINE TAB COMPONENTS
    % =====================================================================
    y_pos = 520; spacing = 35; wBox = 90; % <--- Increased y_pos and spacing
    uilabel(pnlBaseline, 'Position', [20 y_pos 260 22], 'Text', 'Baseline Vehicle Parameters', 'FontWeight', 'bold');
    
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Mass (kgs):');
    massFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 270);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'CG Height (m):');
    cgFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 0.303);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Track Width (m):');
    twFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 1.245);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Wheelbase (m):');
    wbFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 1.530);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Weight Dist (F%):');
    wdfFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 0.50, 'Limits', [0 1]);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'LLTD (F%):');
    lltdFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 0.50, 'Limits', [0 1]);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Lift Coeff (ClA):');
    claFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 2.7);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Drag Coeff (CdA):');
    cdaFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 1.2);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Center of Press (F%):');
    copFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 0.50, 'Limits', [0 1]);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Final Gear Ratio:');
    gearFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 40/11);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Power Multiplier:');
    pwrFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 1.0);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Torque File:');
    torqueFld = uieditfield(pnlBaseline, 'text', 'Position', [160 y_pos wBox 22], 'Value', 'torque_curve.xlsx');  % filename only; resolved from data/powertrain/ automatically
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Roll Stiffness:');
    RS_Fld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 40000, 'Limits', [5000 80000]);
    y_pos = y_pos - spacing; uilabel(pnlBaseline, 'Position', [20 y_pos 140 22], 'Text', 'Camber Gain:');
    IAGFld = uieditfield(pnlBaseline, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 0.75, 'Limits', [0 1]);

    
    % --- Single Run Button ---
    y_pos = y_pos - spacing*1.5;
    uibutton(pnlBaseline, 'Position', [60 y_pos 200 40], 'Text', 'RUN SINGLE SIM', ...
        'ButtonPushedFcn', @runSingle, 'BackgroundColor', [0.85 0.85 0.95], 'FontWeight', 'bold');
        
    % =====================================================================
    % SWEEPS TAB COMPONENTS
    % =====================================================================
    sweepVars = {'Mass', 'CG Height', 'Track Width', 'Wheelbase', 'Weight Distribution', ...
                 'LLTD', 'Lift Coeff (ClA)', 'Drag Coeff (CdA)', 'Center of Pressure', ...
                 'Final Gear', 'Power Multiplier', 'Roll Stiffness', 'Camber Gain'};
                 
    sweepVars2 = [{'None'}, sweepVars];
    
    % --- Sweep 1 Settings ---
    y_pos = 660; % Reset y_pos for the new tab
    uilabel(pnlSweeps, 'Position', [20 y_pos 260 22], 'Text', 'Sweep 1 (X-Axis)', 'FontWeight', 'bold');
    
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Variable 1:');
    varDropDown1 = uidropdown(pnlSweeps, 'Position', [130 y_pos 140 22], 'Items', sweepVars, 'Value', 'Mass', 'ValueChangedFcn', @(~,~) updateLimits(1));
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Sweep 1 Min:');
    minFld1 = uieditfield(pnlSweeps, 'numeric', 'Position', [160 y_pos wBox 22]);
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Sweep 1 Max:');
    maxFld1 = uieditfield(pnlSweeps, 'numeric', 'Position', [160 y_pos wBox 22]);
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Steps 1:');
    stepsFld1 = uieditfield(pnlSweeps, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 10, 'RoundFractionalValues', 'on', 'Limits', [2 100]);
    
    % --- Sweep 2 Settings ---
    y_pos = y_pos - spacing*1.5;
    uilabel(pnlSweeps, 'Position', [20 y_pos 260 22], 'Text', 'Sweep 2 (Y-Axis)', 'FontWeight', 'bold');
    
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Variable 2:');
    varDropDown2 = uidropdown(pnlSweeps, 'Position', [130 y_pos 140 22], 'Items', sweepVars2, 'Value', 'None', 'ValueChangedFcn', @(~,~) updateLimits(2));
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Sweep 2 Min:');
    minFld2 = uieditfield(pnlSweeps, 'numeric', 'Position', [160 y_pos wBox 22]);
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Sweep 2 Max:');
    maxFld2 = uieditfield(pnlSweeps, 'numeric', 'Position', [160 y_pos wBox 22]);
    y_pos = y_pos - spacing; uilabel(pnlSweeps, 'Position', [20 y_pos 140 22], 'Text', 'Steps 2:');
    stepsFld2 = uieditfield(pnlSweeps, 'numeric', 'Position', [160 y_pos wBox 22], 'Value', 10, 'RoundFractionalValues', 'on', 'Limits', [2 100]);
    
    % --- Manual Points Sweep Settings ---
    y_pos = y_pos - spacing*1.5;
    uilabel(pnlSweeps, 'Position', [20 y_pos 260 22], 'Text', 'Manual Points (Var 1 & Var 2)', 'FontWeight', 'bold');
    
    y_pos = y_pos - 100; % Make room for the table
    manualTable = uitable(pnlSweeps, 'Position', [20 y_pos 250 90], ...
        'ColumnName', {'Var 1', 'Var 2'}, 'ColumnEditable', [true, true], ...
        'Data', [0, 0; 0, 0; 0, 0]); 
        
    % --- Table Controls (+ / - Rows) ---
    y_pos = y_pos - 25; 
    uibutton(pnlSweeps, 'Position', [20 y_pos 135 22], 'Text', '+ Add Row', ...
        'ButtonPushedFcn', @addRow, 'FontWeight', 'bold');
    uibutton(pnlSweeps, 'Position', [165 y_pos 135 22], 'Text', '- Remove Row', ...
        'ButtonPushedFcn', @removeRow, 'FontWeight', 'bold');
    
    y_pos = y_pos - spacing*2;
    uibutton(pnlSweeps, 'Position', [60 y_pos 200 40], 'Text', 'RUN MANUAL SWEEP', ...
        'ButtonPushedFcn', @runManualSweep, 'BackgroundColor', [0.95 0.85 0.95], 'FontWeight', 'bold');
        
    % --- Run Sweep Button ---
    y_pos = y_pos - spacing*1.5;
    uibutton(pnlSweeps, 'Position', [60 y_pos 200 40], 'Text', 'RUN SWEEP', ...
        'ButtonPushedFcn', @runSweep, 'BackgroundColor', [0.85 0.95 0.85], 'FontWeight', 'bold');
    
    % ---------------------------------------------------------------------
    % Right Panel: Tab Group Setup
    % ---------------------------------------------------------------------
    rightTabGroup = uitabgroup(gl);
    
    % --- TAB 1: Sweep Results ---
    tabSweep = uitab(rightTabGroup, 'Title', 'Sweep Results');
    glPlots = uigridlayout(tabSweep, [3, 2]); 
    
    axTot = uiaxes(glPlots); axTot.Layout.Row = 1; axTot.Layout.Column = [1 2]; title(axTot, 'Total Points'); grid(axTot, 'on'); 
    axEnd = uiaxes(glPlots); axEnd.Layout.Row = 2; axEnd.Layout.Column = 1; title(axEnd, 'Endurance'); grid(axEnd, 'on'); 
    axAx = uiaxes(glPlots); axAx.Layout.Row = 2; axAx.Layout.Column = 2; title(axAx, 'Autocross'); grid(axAx, 'on'); 
    axSkid = uiaxes(glPlots); axSkid.Layout.Row = 3; axSkid.Layout.Column = 1; title(axSkid, 'Skidpad'); grid(axSkid, 'on'); 
    axAccel = uiaxes(glPlots); axAccel.Layout.Row = 3; axAccel.Layout.Column = 2; title(axAccel, 'Acceleration'); grid(axAccel, 'on'); 
    
    % --- TAB 2: Single Lap Results ---
    tabSingle = uitab(rightTabGroup, 'Title', 'Single Lap Results');
    glSingle = uigridlayout(tabSingle, [1, 1]);
    
    axVel = uiaxes(glSingle);
    title(axVel, 'Endurance: Velocity vs. Distance');
    xlabel(axVel, 'Distance (m)');
    ylabel(axVel, 'Velocity (m/s)');
    grid(axVel, 'on');
    
%     axGGV = uiaxes(glSingle);
%     title(axGGV, 'GGV Envelope Map');
%     xlabel(axGGV, 'Lateral Accel (m/s^2)');
%     ylabel(axGGV, 'Longitudinal Accel (m/s^2)');
%     grid(axGGV, 'on');
    
    updateLimits(1); updateLimits(2);
    
    % ---------------------------------------------------------------------
    % Callbacks & Helper Functions
    % ---------------------------------------------------------------------
    
    function addWatermark(ax)
        text(ax, 0.98, 0.02, 'BFR Lapsim 1.3', 'Units', 'normalized', ...
             'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', ...
             'Color', [0.6 0.6 0.6], 'FontSize', 9, 'FontWeight', 'bold', 'FontName', 'Helvetica');
    end

    function limits = getDefaultLimits(val)
        switch val
            case 'Mass',                limits = [200, 350];
            case 'CG Height',           limits = [0.1, 1];
            case 'Track Width',         limits = [1.000, 1.500];
            case 'Wheelbase',           limits = [1.525, 1.800];
            case 'Weight Distribution', limits = [0.40, 0.60];
            case 'LLTD',                limits = [0.40, 0.60];
            case 'Lift Coeff (ClA)',    limits = [0.0, 5.0];
            case 'Drag Coeff (CdA)',    limits = [0.5, 2.0];
            case 'Center of Pressure',  limits = [0.40, 0.60];
            case 'Final Gear',          limits = [2.5, 4.5];
            case 'Power Multiplier',    limits = [0.8, 1.2];
            case 'Roll Stiffness',      limits = [5000 80000];
            case 'None',                limits = [0, 0];
        end
    end

    function updateLimits(sweepNum)
        if sweepNum == 1
            lims = getDefaultLimits(varDropDown1.Value);
            minFld1.Value = lims(1); maxFld1.Value = lims(2);
            if exist('manualTable', 'var') 
                manualTable.ColumnName{1} = varDropDown1.Value;
                manualTable.Data(:, 1) = 0; 
            end
        else
            if strcmp(varDropDown2.Value, 'None')
                minFld2.Enable = 'off'; maxFld2.Enable = 'off'; stepsFld2.Enable = 'off';
                if exist('manualTable', 'var')
                    manualTable.ColumnName{2} = 'None';
                    manualTable.Data(:, 2) = 0; 
                end
            else
                minFld2.Enable = 'on'; maxFld2.Enable = 'on'; stepsFld2.Enable = 'on';
                lims = getDefaultLimits(varDropDown2.Value);
                minFld2.Value = lims(1); maxFld2.Value = lims(2);
                if exist('manualTable', 'var')
                    manualTable.ColumnName{2} = varDropDown2.Value;
                    manualTable.Data(:, 2) = 0; 
                end
            end
        end
    end

    function runSingle(~, ~)
        rightTabGroup.SelectedTab = tabSingle;
        d = uiprogressdlg(fig, 'Title', 'Running Single Simulation', 'Message', 'Simulating lap...', 'Indeterminate', 'on');
        
        try
            [~, ~, ~, ~, ~, dat] = lapSimFuncV5( ...
                massFld.Value, cgFld.Value, twFld.Value, wbFld.Value, ...
                wdfFld.Value, lltdFld.Value, claFld.Value, cdaFld.Value, ...
                copFld.Value, torqueFld.Value, gearFld.Value, pwrFld.Value, RS_Fld.Value, IAGFld.Value);
            
            delete(axVel.Children); 
%             patch(axVel, dat.X, dat.Y, dat.V, 'EdgeColor', 'Interp', 'FaceColor', 'none', 'LineWidth', 2)
%             axis(axVel, "equal")
            xlim(axVel, 'tight')
            hold(axVel, "off")
            legend(axVel)
            plot(axVel, dat.dist, dat.V, 'LineWidth', 2, 'DisplayName','Simulation')
            hold(axVel, "on")
            plot(axVel, dat.Xreal, dat.Vreal, 'LineWidth', 2, 'DisplayName', 'Telemetry')
%             c = colorbar(axVel);
%             c.Label.String = 'Velocity (m/s)';
            Etitle = sprintf('Endurance: Velocity vs. Distance: Time = %.2f', dat.lapTime);
            title(axVel, Etitle);
            xlabel(axVel, 'X Distance (m)');
            ylabel(axVel, 'Y Distance (m)');
            grid(axVel, 'on');
            
            addWatermark(axVel);
            
%             if isfield(dat, 'ggv')
%                 cla(axGGV); colorbar(axGGV, 'off');
%                 hold(axGGV, 'on');
%                 v_ggv = linspace(0, max(dat.V), 25); 
%                 cmap = colormap(axGGV, 'turbo'); 
%                 theta = linspace(0, 2*pi, 100);
%                 
%                 for k = 1:length(v_ggv)
%                     v_curr = v_ggv(k);
%                     norm_v = (v_curr - min(v_ggv)) / (max(v_ggv) - min(v_ggv) + eps);
%                     c_idx = max(1, min(size(cmap,1), round(norm_v * size(cmap,1))));
%                     color = cmap(c_idx, :);
%                     
%                     Ay_max = fnval(dat.ggv.corneringAy, v_curr);
%                     Ax_pos = fnval(dat.ggv.accel, v_curr);
%                     Ax_neg = fnval(dat.ggv.deccel, v_curr); 
%                     
%                     Ay_pts = Ay_max * cos(theta);
%                     Ax_pts = zeros(size(theta));
%                     for t = 1:length(theta)
%                         if sin(theta(t)) >= 0
%                             Ax_pts(t) = Ax_pos * sin(theta(t)); 
%                         else
%                             Ax_pts(t) = abs(Ax_neg) * sin(theta(t)); 
%                         end
%                     end
%                     plot(axGGV, Ay_pts, Ax_pts, 'Color', color, 'LineWidth', 1.5);
%                 end
%                 
%                 hold(axGGV, 'off');
%                 axis(axGGV, 'equal');
%                 grid(axGGV, 'on');
%                 
%                 try clim(axGGV, [min(v_ggv), max(v_ggv)]); catch; clim(axGGV, [min(v_ggv), max(v_ggv)]); end 
%                 c2 = colorbar(axGGV);
%                 c2.Label.String = 'Velocity (m/s)';
%                 
%                 title(axGGV, 'GGV Envelope Map');
%                 xlabel(axGGV, 'Lateral Accel (m/s^2)');
%                 ylabel(axGGV, 'Longitudinal Accel (m/s^2)');
%                 addWatermark(axGGV);
%             end
            
        catch ME
            close(d); uialert(fig, ['Simulation error: ' ME.message], 'Error'); return;
        end
        close(d);
    end

    function runSweep(~, ~)
        rightTabGroup.SelectedTab = tabSweep;
        
        var1 = varDropDown1.Value;
        var2 = varDropDown2.Value;
        
        is1D = strcmp(var2, 'None');
        if ~is1D && strcmp(var1, var2)
            uialert(fig, 'Sweep Variable 1 and 2 must be different.', 'Invalid Setup');
            return;
        end
        if minFld1.Value >= maxFld1.Value || (~is1D && minFld2.Value >= maxFld2.Value)
            uialert(fig, 'Sweep Max must be greater than Sweep Min.', 'Invalid Range');
            return;
        end
        steps1 = stepsFld1.Value; sweep_vals1 = linspace(minFld1.Value, maxFld1.Value, steps1);
        
        if is1D
            steps2 = 1; sweep_vals2 = 0;
            total_steps = steps1;
            msg = 'Running 1D Sweep';
        else
            steps2 = stepsFld2.Value; sweep_vals2 = linspace(minFld2.Value, maxFld2.Value, steps2);
            total_steps = steps1 * steps2;
            msg = 'Running 2D Sweep';
        end
        
        d = uiprogressdlg(fig, 'Title', msg, 'Message', 'Simulating...', 'Cancelable', 'on');
        
        pts_tot = zeros(steps2, steps1); pts_end = zeros(steps2, steps1);
        pts_ax  = zeros(steps2, steps1); pts_skid = zeros(steps2, steps1);
        pts_accel = zeros(steps2, steps1);
        
        count = 0;
        for j = 1:steps2
            for i = 1:steps1
                if d.CancelRequested, return; end
                
                count = count + 1;
                d.Value = count / total_steps;
                d.Message = sprintf('Evaluating point %d of %d...', count, total_steps);
                
                p = struct('m', massFld.Value, 'h_cg', cgFld.Value, 'tw', twFld.Value, ...
                           'wb', wbFld.Value, 'wdf', wdfFld.Value, 'lltd', lltdFld.Value, ...
                           'cla', claFld.Value, 'cda', cdaFld.Value, 'cop', copFld.Value, ...
                           't_file', torqueFld.Value, 'f_gear', gearFld.Value, 'p_mult', pwrFld.Value, 'RS', RS_Fld.Value, 'IAG', IAGFld.Value);
                
                if is1D
                    varsToAssign = {var1, sweep_vals1(i)};
                else
                    varsToAssign = {var1, sweep_vals1(i); var2, sweep_vals2(j)};
                end
                
                for v = 1:size(varsToAssign, 1)
                    switch varsToAssign{v,1}
                        case 'Mass', p.m = varsToAssign{v,2};
                        case 'CG Height', p.h_cg = varsToAssign{v,2};
                        case 'Track Width', p.tw = varsToAssign{v,2};
                        case 'Wheelbase', p.wb = varsToAssign{v,2};
                        case 'Weight Distribution', p.wdf = varsToAssign{v,2};
                        case 'LLTD', p.lltd = varsToAssign{v,2};
                        case 'Lift Coeff (ClA)', p.cla = varsToAssign{v,2};
                        case 'Drag Coeff (CdA)', p.cda = varsToAssign{v,2};
                        case 'Center of Pressure', p.cop = varsToAssign{v,2};
                        case 'Final Gear', p.f_gear = varsToAssign{v,2};
                        case 'Power Multiplier', p.p_mult = varsToAssign{v,2};
                        case 'Roll Stiffness', p.RS = varsToAssign{v,2};
                        case 'Camber Gain', p.IAG = varsToAssign{v,2};
                    end
                end
                
                try
                    [pts_tot(j,i), pts_end(j,i), pts_ax(j,i), pts_skid(j,i), pts_accel(j,i), ~] = ...
                        lapSimFuncV5(p.m, p.h_cg, p.tw, p.wb, p.wdf, p.lltd, p.cla, p.cda, p.cop, p.t_file, p.f_gear, p.p_mult, p.RS, p.IAG);
                catch ME
                    close(d); uialert(fig, ['Simulation error: ' ME.message], 'Error'); return;
                end
            end
        end
        
        cla(axTot); cla(axEnd); cla(axAx); cla(axSkid); cla(axAccel);
        colorbar(axTot, 'off'); colorbar(axEnd, 'off'); colorbar(axAx, 'off'); colorbar(axSkid, 'off'); colorbar(axAccel, 'off');
        
        if is1D
            plot(axTot, sweep_vals1, pts_tot, '-ok', 'LineWidth', 2); title(axTot, sprintf('Total Points vs. %s (/675)', var1)); xlabel(axTot, var1); ylabel(axTot, 'Points');
            plot(axEnd, sweep_vals1, pts_end, '-x', 'LineWidth', 1.5, 'Color', [0 0.4470 0.7410]); title(axEnd, sprintf('Endurance vs. %s', var1)); xlabel(axEnd, var1); ylabel(axEnd, 'Points');
            plot(axAx, sweep_vals1, pts_ax, '-s', 'LineWidth', 1.5, 'Color', [0.8500 0.3250 0.0980]); title(axAx, sprintf('Autocross vs. %s', var1)); xlabel(axAx, var1); ylabel(axAx, 'Points');
            plot(axSkid, sweep_vals1, pts_skid, '-d', 'LineWidth', 1.5, 'Color', [0.9290 0.6940 0.1250]); title(axSkid, sprintf('Skidpad vs. %s', var1)); xlabel(axSkid, var1); ylabel(axSkid, 'Points');
            plot(axAccel, sweep_vals1, pts_accel, '-^', 'LineWidth', 1.5, 'Color', [0.4940 0.1840 0.5560]); title(axAccel, sprintf('Acceleration vs. %s', var1)); xlabel(axAccel, var1); ylabel(axAccel, 'Points');
        else
            [X, Y] = meshgrid(sweep_vals1, sweep_vals2);
            levels = 15; 
            
            contourf(axTot, X, Y, real(pts_tot), levels, 'LineStyle', 'none'); hold(axTot, 'on'); plot(axTot, X(:), Y(:), 'k.', 'MarkerSize', 8); hold(axTot, 'off');
            title(axTot, 'Total Points'); xlabel(axTot, var1); ylabel(axTot, var2); colorbar(axTot);
            
            contourf(axEnd, X, Y, real(pts_end), levels, 'LineStyle', 'none'); hold(axEnd, 'on'); plot(axEnd, X(:), Y(:), 'k.', 'MarkerSize', 8); hold(axEnd, 'off');
            title(axEnd, 'Endurance'); xlabel(axEnd, var1); ylabel(axEnd, var2); colorbar(axEnd);
            
            contourf(axAx, X, Y, real(pts_ax), levels, 'LineStyle', 'none'); hold(axAx, 'on'); plot(axAx, X(:), Y(:), 'k.', 'MarkerSize', 8); hold(axAx, 'off');
            title(axAx, 'Autocross'); xlabel(axAx, var1); ylabel(axAx, var2); colorbar(axAx);
            
            contourf(axSkid, X, Y, real(pts_skid), levels, 'LineStyle', 'none'); hold(axSkid, 'on'); plot(axSkid, X(:), Y(:), 'k.', 'MarkerSize', 8); hold(axSkid, 'off');
            title(axSkid, 'Skidpad'); xlabel(axSkid, var1); ylabel(axSkid, var2); colorbar(axSkid);
            
            contourf(axAccel, X, Y, real(pts_accel), levels, 'LineStyle', 'none'); hold(axAccel, 'on'); plot(axAccel, X(:), Y(:), 'k.', 'MarkerSize', 8); hold(axAccel, 'off');
            title(axAccel, 'Acceleration'); xlabel(axAccel, var1); ylabel(axAccel, var2); colorbar(axAccel);
            
            manData = manualTable.Data;
            if any(manData(:) ~= 0) 
                hold(axTot, 'on'); plot(axTot, manData(:,1), manData(:,2), '-w*', 'LineWidth', 1.5, 'MarkerSize', 8); hold(axTot, 'off');
                hold(axEnd, 'on'); plot(axEnd, manData(:,1), manData(:,2), '-w*', 'LineWidth', 1.5, 'MarkerSize', 8); hold(axEnd, 'off');
                hold(axAx, 'on'); plot(axAx, manData(:,1), manData(:,2), '-w*', 'LineWidth', 1.5, 'MarkerSize', 8); hold(axAx, 'off');
                hold(axSkid, 'on'); plot(axSkid, manData(:,1), manData(:,2), '-w*', 'LineWidth', 1.5, 'MarkerSize', 8); hold(axSkid, 'off');
                hold(axAccel, 'on'); plot(axAccel, manData(:,1), manData(:,2), '-w*', 'LineWidth', 1.5, 'MarkerSize', 8); hold(axAccel, 'off');
            end
        end
        
        addWatermark(axTot); addWatermark(axEnd); addWatermark(axAx); 
        addWatermark(axSkid); addWatermark(axAccel);
        close(d);
    end

    function runManualSweep(~, ~)
        rightTabGroup.SelectedTab = tabSweep;
        manData = manualTable.Data;
        manData = manData(any(manData, 2), :); 
        numSetups = size(manData, 1);
        
        if numSetups == 0
            uialert(fig, 'Please enter manual points in the table first.', 'Empty Table');
            return;
        end
        
        var1 = varDropDown1.Value;
        var2 = varDropDown2.Value;
        
        d = uiprogressdlg(fig, 'Title', 'Running Manual Path', 'Message', 'Simulating...', 'Cancelable', 'on');
        
        pts_tot = zeros(1, numSetups); pts_end = zeros(1, numSetups);
        pts_ax  = zeros(1, numSetups); pts_skid = zeros(1, numSetups);
        pts_accel = zeros(1, numSetups);
        
        for i = 1:numSetups
            if d.CancelRequested, return; end
            d.Value = i / numSetups;
            d.Message = sprintf('Evaluating manual setup %d of %d...', i, numSetups);
            
            p = struct('m', massFld.Value, 'h_cg', cgFld.Value, 'tw', twFld.Value, ...
                       'wb', wbFld.Value, 'wdf', wdfFld.Value, 'lltd', lltdFld.Value, ...
                       'cla', claFld.Value, 'cda', cdaFld.Value, 'cop', copFld.Value, ...
                       't_file', torqueFld.Value, 'f_gear', gearFld.Value, 'p_mult', pwrFld.Value, 'RS', RS_Fld.Value, 'IAG', IAGFld.Value);
            
            varsToAssign = {var1, manData(i,1); var2, manData(i,2)};
            
            for v = 1:size(varsToAssign, 1)
                switch varsToAssign{v,1}
                    case 'Mass', p.m = varsToAssign{v,2};
                    case 'CG Height', p.h_cg = varsToAssign{v,2};
                    case 'Track Width', p.tw = varsToAssign{v,2};
                    case 'Wheelbase', p.wb = varsToAssign{v,2};
                    case 'Weight Distribution', p.wdf = varsToAssign{v,2};
                    case 'LLTD', p.lltd = varsToAssign{v,2};
                    case 'Lift Coeff (ClA)', p.cla = varsToAssign{v,2};
                    case 'Drag Coeff (CdA)', p.cda = varsToAssign{v,2};
                    case 'Center of Pressure', p.cop = varsToAssign{v,2};
                    case 'Final Gear', p.f_gear = varsToAssign{v,2};
                    case 'Power Multiplier', p.p_mult = varsToAssign{v,2};
                end
            end
            
            try
                [pts_tot(i), pts_end(i), pts_ax(i), pts_skid(i), pts_accel(i), ~] = ...
                    lapSimFuncV5(p.m, p.h_cg, p.tw, p.wb, p.wdf, p.lltd, p.cla, p.cda, p.cop, p.t_file, p.f_gear, p.p_mult);
            catch ME
                close(d); uialert(fig, ['Simulation error: ' ME.message], 'Error'); return;
            end
        end
        
        cla(axTot); cla(axEnd); cla(axAx); cla(axSkid); cla(axAccel);
        colorbar(axTot, 'off'); colorbar(axEnd, 'off'); colorbar(axAx, 'off'); colorbar(axSkid, 'off'); colorbar(axAccel, 'off');
        
        x_steps = 1:numSetups; 
        
        plot(axTot, x_steps, pts_tot, '-ok', 'LineWidth', 2); title(axTot, 'Total Points vs. Manual Setup Step'); xlabel(axTot, 'Setup #'); ylabel(axTot, 'Points');
        plot(axEnd, x_steps, pts_end, '-x', 'LineWidth', 1.5, 'Color', [0 0.4470 0.7410]); title(axEnd, 'Endurance'); xlabel(axEnd, 'Setup #');
        plot(axAx, x_steps, pts_ax, '-s', 'LineWidth', 1.5, 'Color', [0.8500 0.3250 0.0980]); title(axAx, 'Autocross'); xlabel(axAx, 'Setup #');
        plot(axSkid, x_steps, pts_skid, '-d', 'LineWidth', 1.5, 'Color', [0.9290 0.6940 0.1250]); title(axSkid, 'Skidpad'); xlabel(axSkid, 'Setup #');
        plot(axAccel, x_steps, pts_accel, '-^', 'LineWidth', 1.5, 'Color', [0.4940 0.1840 0.5560]); title(axAccel, 'Acceleration'); xlabel(axAccel, 'Setup #');
        
        addWatermark(axTot); addWatermark(axEnd); addWatermark(axAx); addWatermark(axSkid); addWatermark(axAccel);
        close(d);
    end

    function addRow(~, ~)
        currentData = manualTable.Data;
        manualTable.Data = [currentData; 0, 0];
    end

    function removeRow(~, ~)
        currentData = manualTable.Data;
        if size(currentData, 1) > 1
            manualTable.Data = currentData(1:end-1, :);
        else
            manualTable.Data = [0, 0];
        end
    end
end