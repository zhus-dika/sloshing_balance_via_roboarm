function u = read_feed_packet_box_v2_2(feedPath, flagPath, timeoutSeconds, lastTime)
% Optional MATLAB-side file reader, for integration into the existing exchange.
% Reads only: it does NOT send pose, reset Fluent, or change scheduling.
% Not a direct replacement for an unseen Simulink block; MATLAB execution untested.
if nargin < 3, timeoutSeconds = 120; end
if nargin < 4, lastTime = -Inf; end
assert(isscalar(timeoutSeconds) && isfinite(timeoutSeconds) && timeoutSeconds > 0, ...
    'Invalid timeout.');
start = tic;
while true
    errorPath = [char(feedPath), '.error'];
    if isfile(errorPath)
        error('BOX_V2_2:FluentFault', '%s', fileread(errorPath));
    end
    if isfile(flagPath)
        text = fileread(feedPath);
        [u, count, message, next] = sscanf(text, '%f');
        if count ~= 30 || ~isempty(strtrim(text(next:end))) || ~isempty(message)
            error('BOX_V2_2:Packet', 'Expected exactly 30 numeric fields.');
        end
        if ~all(isfinite(u)) || u(1) <= lastTime
            error('BOX_V2_2:Packet', 'Nonfinite, duplicate, or stale packet; reset lastTime after an episode reset.');
        end
        delete(flagPath); % Acknowledge only after a complete numeric packet.
        return
    end
    if toc(start) > timeoutSeconds
        error('BOX_V2_2:Timeout', 'Timed out waiting for Fluent feed; inspect Fluent console and diagnostic/fault CSV.');
    end
    pause(0.01)
end
end
