function [overshoot, settlingTime] = analyze_response(time, response, steadyStateValue)
    % Analyze overshoot and settling time of a response
    % Inputs:
    %   time - time vector (Nx1)
    %   response - response vector (Nx1)
    %   steadyStateValue - expected steady state (default 0 if not provided)
    % Outputs:
    %   overshoot - peak overshoot value
    %   settlingTime - time when response stays within ±2% band of steady state

    if nargin < 3
        steadyStateValue = 0;
    end

    % Calculate overshoot
    peak = max(response);
    overshoot = peak - steadyStateValue;

    % Define ±2% settling band around steady state
    tolerance =  max(abs(steadyStateValue), 1); % avoid zero tolerance if steadyStateValue=0
    upperBound = steadyStateValue + tolerance;
    lowerBound = steadyStateValue - tolerance;

    % Find indices where response is within settling band
    withinBounds = (response >= lowerBound) & (response <= upperBound);

    % Find the last time it leaves the band
    settlingIndex = find(~withinBounds, 1, 'last');

    if isempty(settlingIndex)
        settlingTime = 0; % never leaves band
    elseif settlingIndex == length(time)
        settlingTime = time(end); % last sample
    else
        settlingTime = time(settlingIndex);
    end
end
