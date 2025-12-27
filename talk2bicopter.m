function [data] = talk2bicopter(ipaddr, n_outputs, u)
% ---- TALK2BICOPTER ----
% Send 'u' to the Bicopter, and return response data.
% The last Bicopter output must be the status signal.
%
% ---- ARGUMENTS ----
% 1) ipaddr: string with the Bicopter IP address. (e.g. 192.168.137.133)
% 2) n_outputs: Number of signals defined in Simulink as Bicopter outputs.
% 3) u: the input signal that will arrive to the Bicopter via Wifi
%
% ---- RETURNS ----
% 1) data: Bicopter outputs as a matrix with 'n_output' columns and the
% same rows as elements in 'u'.
    
    PORT = 25000;
    DELAY = 1.5; % seconds
    DELTA = 0.01; % seconds

    samples_delay = DELAY/DELTA;
    dur = length(u);
    % Start TCP connection
    tcp = tcpclient(ipaddr, PORT);
    % Await until data is available
    flush(tcp); % clear any old data
    write(tcp, 0, 'single'); % First write to check connection
    pause(DELAY);
    write(tcp, u, 'single'); % Send all data
    en = 0;
    while(en == 0) % If en == 1, responses are available
        data = read(tcp, n_outputs, 'double');
        en = data(n_outputs);
    end
    % Collect experiment data
    data = read(tcp, n_outputs*(dur + samples_delay), 'double');
    data = reshape(data,[n_outputs, dur + samples_delay])';
    % Cut the first DELAY seconds
    data = data(samples_delay+1:end, :);
    % Close connection
    flush(tcp);
    clear tcp;
end