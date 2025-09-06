function settled = check_settling_time(t, signal_deg, tol_deg, settle_time)
    % Returns true if signal stays within ±tol_deg after settle_time
    
    idx = find(t >= settle_time, 1, 'first');
    if isempty(idx)
        settled = false;
        return;
    end
    
    signal_after = signal_deg(idx:end);
    if all(abs(signal_after) <= tol_deg)
        settled = true;
    else
        settled = false;
    end
end
