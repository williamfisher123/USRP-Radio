clear all; close all; clc;

%% 1. Load Shared Parameters
if isfile('usrp_params.mat')
   load('usrp_params.mat');
else
   error('usrp_params.mat not found. Run usrp_params_setup.m first!');
end

fprintf('=== USRP Receiver (Blind Wireless Mode) ===\n');
fprintf('Using RX Gain: %d dB\n', rx_gain);

%% 2. USRP Receiver Setup
master_clock_rate = 100e6;
decim_factor      = master_clock_rate / fs_usrp;
capture_time      = 1.5; 
samples_per_frame = round(capture_time * fs_usrp);
rx = comm.SDRuReceiver(...
   'Platform',         'N200/N210/USRP2', ...
   'IPAddress',        rx_ip, ...
   'CenterFrequency',  fc_rf, ...
   'DecimationFactor', decim_factor, ...
   'Gain',             rx_gain, ...
   'SamplesPerFrame',  samples_per_frame, ...
   'OutputDataType',   'double');

%% 3. Signal Capture
fprintf('Capturing %.1f seconds of signal over the air...\n', capture_time);
for i = 1:3
   step(rx); 
end
[rx_signal, ~, err] = step(rx);
if err ~= 0
   warning('Hardware error detected. Code: %d', err);
end
release(rx);
rx_signal = rx_signal - mean(rx_signal);

%% 4. Matched Filtering
g_rx    = srrc(D, alpha, L);
rx_filt = conv(rx_signal, g_rx, 'same');

%% 5. Frame Synchronization (Cross-Correlation)
pilots   = makepilots(pilot_type);
pilot_up = zeros(length(pilots) * L, 1);
pilot_up(1:L:end) = pilots;
[corr_vals, lags] = xcorr(rx_filt, pilot_up);
[~, max_idx]      = max(abs(corr_vals));
coarse_start      = lags(max_idx) + 1;

%% 6. Timing Recovery (CMA Variance)
offsets          = -floor(L/2) : floor(L/2);
cma_var          = zeros(1, length(offsets));
symbols_per_char = 8 / log2(M);

sync_word      = 'SYNC';
num_sync_chars = length(sync_word);

% Calculate total symbols: Pilots + Sync + Payload + CRC
num_data_symbols = (num_sync_chars + max_chars + 2) * symbols_per_char; 
total_symbols    = length(pilots) + num_data_symbols;

for k = 1:length(offsets)
   idx = coarse_start + offsets(k) + (0:total_symbols-1)*L;
   if max(idx) <= length(rx_filt) && min(idx) >= 1
       samps      = rx_filt(idx);
       cma_var(k) = var(abs(samps).^2);
   else
       cma_var(k) = inf;
   end
end
[~, best_idx] = min(cma_var);
best_offset   = offsets(best_idx);
start_idx     = coarse_start + best_offset;

%% 7 & 8. Advanced Decoding (Sync Word Ambiguity Resolution & CRC)
best_sync_ber     = 1.0;
best_decoded      = repmat('?', 1, max_chars);
best_rx_data_corr = zeros(num_data_symbols, 1);
best_crc_flag     = true; 

expected_sync_bits = (dec2bin(sync_word, 8) - '0').';
expected_sync_bits = expected_sync_bits(:);

for sym_shift = -2:2
   test_start_idx = start_idx + (sym_shift * L);
   packet_idx     = test_start_idx + (0:total_symbols-1)*L;
   if max(packet_idx) > length(rx_filt) || min(packet_idx) < 1
       continue;
   end
   rx_symbols  = rx_filt(packet_idx);
   rx_pilots   = rx_symbols(1:length(pilots));
   rx_data_raw = rx_symbols(length(pilots)+1 : end);
   rx_pilots   = rx_pilots(:);
   rx_data_raw = rx_data_raw(:);
   pilots_col  = pilots(:);
   
   phase_diff      = angle(rx_pilots .* conj(pilots_col));
   unwrapped_phase = unwrap(phase_diff);
   x_axis          = (1:length(pilots_col)).';
   p               = polyfit(x_axis, unwrapped_phase, 1);
   phase_drift_per_sym = p(1);
   initial_phase       = p(2);
   
   n_data                = (length(pilots_col) + (1:length(rx_data_raw))).';
   correction_vector     = exp(-1i * (phase_drift_per_sym * n_data + initial_phase));
   base_corrected_data   = rx_data_raw .* correction_vector;
   
   for phase_rotation = [0, pi/2, pi, 3*pi/2]
       test_data_corr = base_corrected_data * exp(1i * phase_rotation);
       test_data_corr = test_data_corr ./ mean(abs(test_data_corr));
       
       try
           % Decode the full string
           decoded_full_string = psk2char(test_data_corr, M);
           
           % Extract parts: Sync (4), Message (max_chars), CRC (2)
           rx_sync      = decoded_full_string(1 : num_sync_chars);
           rx_message   = decoded_full_string(num_sync_chars+1 : num_sync_chars+max_chars);
           rx_crc_chars = decoded_full_string(num_sync_chars+max_chars+1 : end);
           
           % Evaluate Sync Word Phase Locking
           rx_sync_bits = (dec2bin(rx_sync, 8) - '0').';
           rx_sync_bits = rx_sync_bits(:);
           
           min_len_sync = min(length(expected_sync_bits), length(rx_sync_bits));
           sync_bit_errors = sum(expected_sync_bits(1:min_len_sync) ~= rx_sync_bits(1:min_len_sync));
           sync_bit_errors = sync_bit_errors + abs(length(expected_sync_bits) - length(rx_sync_bits));
           current_sync_ber = sync_bit_errors / max(length(expected_sync_bits), length(rx_sync_bits));
           
           % Lock on the best phase using the Sync Word
           if current_sync_ber < best_sync_ber
               best_sync_ber     = current_sync_ber;
               best_decoded      = rx_message;
               best_rx_data_corr = test_data_corr;
               
               % Calculate CRC on the blind payload
               rx_msg_bits = logical(reshape((dec2bin(rx_message, 8) - '0').', [], 1));
               rx_crc_bits = logical(reshape((dec2bin(rx_crc_chars, 8) - '0').', [], 1));
               
               crcDet = comm.CRCDetector([16 12 5 0]);
               [~, crc_error_flag] = crcDet([rx_msg_bits; rx_crc_bits]);
               
               best_crc_flag = crc_error_flag;
           end
       catch
           continue;
       end
   end
end

rx_data_corr    = best_rx_data_corr;
decoded_message = best_decoded;

fprintf('\nDecoding finished.\n');
fprintf('Decoded Message: "%s"\n', decoded_message);
if best_crc_flag
    fprintf('CRC Status: FAILED (The packet contains errors)\n');
else
    fprintf('CRC Status: PASSED (The packet is perfect!)\n');
end

%% 9. Dashboard Visualization
figure('Name', 'USRP Receiver Extended Diagnostics', 'Position', [50, 50, 1400, 900]);
subplot(3, 3, 1);
num_pts = min(1000, length(rx_signal));
plot(1:num_pts, real(rx_signal(1:num_pts)), 'b'); hold on;
plot(1:num_pts, imag(rx_signal(1:num_pts)), 'r');
title('1. Raw IQ Data (First 1000 Pts)'); xlabel('Sample'); ylabel('Amplitude');
legend('In-Phase (I)', 'Quadrature (Q)', 'Location', 'best'); grid on; axis tight;

subplot(3, 3, 2);
[Pxx, F] = pwelch(rx_filt, [], [], [], fs_usrp, 'centered');
plot(F/1e6, 10*log10(Pxx), 'b', 'LineWidth', 1.2);
title('2. Spectrum of Transmission'); xlabel('Frequency (MHz)'); ylabel('Power/Frequency (dB/Hz)'); grid on; axis tight;

subplot(3, 3, 3);
plot(lags, abs(corr_vals), 'k');
title('3. Frame Sync Cross-Correlation'); xlabel('Lag (samples)'); ylabel('Magnitude');
xlim([coarse_start-500, coarse_start+500]); grid on;

subplot(3, 3, 4);
bar(offsets, cma_var, 'FaceColor', [0.2 0.6 0.8]); hold on;
plot(best_offset, cma_var(best_idx), 'r*', 'MarkerSize', 10, 'LineWidth', 2);
title('4. CMA Variance (Timing Recovery)'); xlabel('Sample Offset (Around Peak)'); ylabel('Variance of |r|^2'); grid on;

subplot(3, 3, 5);
scatter(real(rx_data_corr), imag(rx_data_corr), 40, 'b', 'filled'); hold on;
xline(0, 'r--', 'LineWidth', 1.5); yline(0, 'r--', 'LineWidth', 1.5);
title('5. Corrected Data Constellation'); xlabel('In-Phase (I)'); ylabel('Quadrature (Q)');
axis([-2 2 -2 2]); grid on; axis square;

subplot(3, 3, 6);
I_dist = abs(real(rx_data_corr));
Q_dist = abs(imag(rx_data_corr));
histogram(I_dist, 20, 'FaceColor', 'b', 'FaceAlpha', 0.5); hold on;
histogram(Q_dist, 20, 'FaceColor', 'r', 'FaceAlpha', 0.5);
title('6. Dist. from Decision Boundary'); xlabel('Distance to Origin Axis (|I| & |Q|)'); ylabel('Symbol Count');
legend('I-Dist', 'Q-Dist', 'Location', 'best'); grid on;

subplot(3, 3, [7, 8, 9]);
axis off; rectangle('Position', [0 0 1 1], 'EdgeColor', 'k', 'LineWidth', 2);
text(0.05, 0.70, ['Decoded Payload : ', decoded_message],  'FontSize', 14, 'FontName', 'Courier', 'Interpreter', 'none');

if best_sync_ber == 0
   c_sync = [0 0.6 0]; 
else
   c_sync = [0.8 0 0]; 
end
text(0.05, 0.45, sprintf('Sync Word BER   : %.4f', best_sync_ber), 'FontSize', 14, 'FontWeight', 'bold', 'Color', c_sync);

if best_crc_flag
    text(0.05, 0.25, 'CRC: FAILED (Errors detected in payload)', 'FontSize', 16, 'FontWeight', 'bold', 'Color', [0.8 0 0]);
else
    text(0.05, 0.25, 'CRC: PASSED (Perfect Decode!)', 'FontSize', 16, 'FontWeight', 'bold', 'Color', [0 0.6 0]);
end
title('7. System Performance Summary', 'FontSize', 14);
