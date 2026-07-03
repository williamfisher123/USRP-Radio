function [str, bits] = psk2char(y, M)
% PSK2CHAR  Decode M-PSK symbols back to a text string.
%
%   [str, bits] = psk2char(y, M)
%
%   This is the inverse of char2psk. It takes noisy complex-valued
%   symbols and maps each one to the nearest QPSK constellation point
%   (minimum distance detection), then converts the resulting bits
%   back to ASCII characters.
%
%   Inputs:
%       y    — row vector of received complex-valued symbols
%       M    — constellation size: 2 or 'bpsk' for BPSK
%                                  4 or 'qpsk' for QPSK
%   Outputs:
%       str  — decoded character string
%       bits — row vector of decoded logical bits
%
%   QPSK Decision Regions (from Figure 3.1b):
%     The complex plane is divided into four quadrants.
%     Each symbol is mapped to the nearest constellation point
%     by testing the sign of the real and imaginary parts.
%
%       Quadrant       Decision     Label   Bits [MSB LSB]
%       ──────────     ────────     ─────   ──────────────
%       I  (+, +)      (+1+j)/√2     3         11
%       II (-, +)      (-1+j)/√2     1         01
%       III(-, -)      (-1-j)/√2     0         00
%       IV (+, -)      (+1-j)/√2     2         10
%
%     MSB = (real(y) >= 0)    →  1 if positive, 0 if negative
%     LSB = (imag(y) >= 0)    →  1 if positive, 0 if negative
%     Label = 2*MSB + LSB     →  maps to {0, 1, 2, 3}
%
%   See also: char2psk

%% Input validation
if nargin ~= 2
    error('psk2char requires two input arguments: y and M.')
end
if ~isnumeric(y) || isempty(y)
    error('Input y must be a non-empty numeric vector.')
end

%% Step 1: Minimum distance detection (symbol slicing)
%  Map each noisy symbol to the nearest constellation point
%  by checking which quadrant it falls in.
switch M
    case {2, 'bpsk', 'BPSK'}
        M = 2;
        % BPSK: decision boundary is the imaginary axis
        %   real(y) >= 0  →  symbol +1  →  bit 1  →  label 1
        %   real(y) <  0  →  symbol -1  →  bit 0  →  label 0
        labels = double(real(y) >= 0);

    case {4, 'qpsk', 'QPSK'}
        M = 4;
        % QPSK: decision boundaries are the real and imaginary axes
        %   MSB from real part, LSB from imaginary part
        msb = double(real(y) >= 0);    % I channel → MSB
        lsb = double(imag(y) >= 0);    % Q channel → LSB
        labels = 2*msb + lsb;          % combine: 0, 1, 2, or 3

    otherwise
        error('M must be 2 (BPSK) or 4 (QPSK).')
end

%% Step 2: Labels → bits
%  Each label is converted to log2(M) bits using dec2bin.
%  The bits are then reshaped into groups of 8 (one per ASCII char).
N_chars = length(labels) * log2(M) / 8;    % number of characters
tmp     = dec2bin(labels, log2(M));          % each label → bit string
strbin  = reshape(tmp.', 8, N_chars).';     % group into 8-bit chars

%% Step 3: Bits as logical array
bits = logical(bin2dec(reshape(tmp.', 1, N_chars*8).').');

%% Step 4: Binary → ASCII → characters
str = char(bin2dec(strbin)).';

end
