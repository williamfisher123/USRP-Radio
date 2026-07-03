%% Transmitter for Error Detection using Preamble: "SYNC"%%
clear all; close all; clc;
%% 1. Load Shared Parameters
if isfile('usrp_params.mat')
load('usrp_params.mat');
else
error('usrp_params.mat not found. Run usrp_params_setup.m first!');
end
%% 2. Message Preparation
message = input('Enter the message you want to transmit: ', 's');
fprintf('Your message is: "%s"\n', message);
if length(message) > max_chars
message = message(1:max_chars);
else
message = [message, repmat(' ', 1, max_chars - length(message))];
end
fprintf('=== USRP Transmitter (Wired Coaxial Mode) ===\n');
fprintf('Message to transmit: "%s"\n', message);
%% 3. Symbol Mapping & Framing (Sync Word + Payload + CRC)
% Convert the padded message to bits to calculate the 16-bit CRC
msg_bits = logical(reshape((dec2bin(message, 8) - '0').', [], 1));
crcGen = comm.CRCGenerator([16 12 5 0]);
coded_bits = crcGen(msg_bits);
%%%%-- REMOVE FOR NO CRC RECIEVER --%%%%
% Extract the 16 CRC bits and pack them into 2 ASCII characters 
crc_bits = coded_bits(end-15:end);
crc_chars = char(bin2dec(reshape(char(crc_bits + '0'), 8, 2).')).';
% Add the Sync Word for the receiver's phase lock
sync_word = 'SYNC'; 
tx_string = [sync_word, message, crc_chars];
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Convert characters to M-PSK symbols
data_symbols = char2psk(tx_string, M);
% Generate and prepend pilots for frame synchronization
pilots = makepilots(pilot_type);
pilots = pilots(:);
data_symbols = data_symbols(:);
tx_symbols = [pilots; data_symbols];
%% 4. Upsampling
tx_up = zeros(length(tx_symbols) * L, 1);
tx_up(1:L:end) = tx_symbols;
%% 5. Pulse Shaping (Baseband Modulation)
g_tx = srrc(D, alpha, L);
tx_sig_baseband = conv(tx_up, g_tx, 'same');
max_val = max(max(abs(real(tx_sig_baseband))), max(abs(imag(tx_sig_baseband))));
tx_sig_baseband = tx_sig_baseband / max_val;
%% 6. USRP Transmitter Setup
master_clock_rate = 100e6;
interp_factor = master_clock_rate / fs_usrp;
Tx = comm.SDRuTransmitter(...
'Platform', 'N200/N210/USRP2', ...
'IPAddress', tx_ip, ...
'CenterFrequency', fc_rf, ...
'InterpolationFactor', interp_factor, ...
'Gain', tx_gain, ...
'UnderrunOutputPort', true);
%% 7. Transmission Loop
fprintf('\nConnecting to USRP at %s...\n', tx_ip);
fprintf('Starting continuous transmission. Press Ctrl+C in the Command Window to stop.\n');
try
while true
step(Tx, tx_sig_baseband);
end
catch ME
if strcmp(ME.identifier, 'MATLAB:dispatcher:InexactMatch') || contains(ME.message, 'Interrupt')
fprintf('\nTransmission stopped by user.\n');
else
rethrow(ME);
end
end
release(Tx);
fprintf('USRP hardware released.\n');