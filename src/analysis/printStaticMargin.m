function printStaticMargin(params)
%PRINTSTATICMARGIN  Print static margin (in calibers) at a few Mach numbers.
%  Same check that used to sit inline in main_sim.m / main_sim_controller.m.

aeroTable = params.aeroTable;
fprintf('\n--- Static margin check ---\n');
for Mtest = [0.1, 0.5, 1.0, 2.0]
    if Mtest > aeroTable(end,1);  continue;  end
    [~,~,~,~,~,~, xcp, xcg_t] = aeroCoeffs(Mtest, aeroTable);
    SM_pct = (xcp - xcg_t) / params.Lref * 100;
    if SM_pct < 0
        fprintf('  Mach %.1f: SM=%.1f%%cal  <<< UNSTABLE\n', Mtest, SM_pct);
    else
        fprintf('  Mach %.1f: SM=%.1f%%cal  (stable)\n', Mtest, SM_pct);
    end
end
fprintf('---------------------------\n\n');
end
