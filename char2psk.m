function [a, bits] = char2psk(str, M)
% CHAR2PSK  Convert a text string to PSK symbols.
%
%   [a, bits] = char2psk(str, M)
%
%   Inputs:
%       str   - character string (e.g., 'Hello World')
%       M     - constellation size: 2 or 'bpsk' for BPSK
%                                   4 or 'qpsk' for QPSK
%   Outputs:
%       a     - row vector of complex-valued PSK symbols (unit energy)
%       bits  - row vector of logical bits
%
%   QPSK Gray Code Mapping (Table 3.1b):
%       bits [MSB LSB]    symbol
%       --------------------------
%            11        (+1 +j)/sqrt(2)
%            01        (-1 +j)/sqrt(2)
%            00        (-1 -j)/sqrt(2)
%            10        (+1 -j)/sqrt(2)
%
%   The MSB controls the I (real) channel: 1 -> +1, 0 -> -1
%   The LSB controls the Q (imag) channel: 1 -> +1, 0 -> -1
%
%   See also: psk2char

%% Input validation
if nargin ~= 2
    error('char2psk requires two input arguments: str and M.')
end

%% Step 1: Convert text to a bit string
%   'Hello' -> [72 101 108 108 111] -> '0100100001100101...'
str_decimal = double(str);                          % ASCII values
str_binary  = dec2bin(str_decimal, 8);              % each char -> 8-bit row
bits_char   = reshape(str_binary.', 1, []);         % flatten row-by-row into one string
bits        = (bits_char == '1');                    % convert '0'/'1' chars to logical

%% Step 2: Map bits to PSK symbols
switch M
    case {2, 'bpsk', 'BPSK'}
        % BPSK: one bit per symbol
        %   bit 1  ->  +1
        %   bit 0  ->  -1
        a = 2*bits - 1;

    case {4, 'qpsk', 'QPSK'}
        % QPSK: two bits per symbol (MSB first)
        %   The key insight: each bit independently maps to +1 or -1
        %   MSB -> I channel,  LSB -> Q channel
        msb = bits(1:2:end);    % odd-indexed bits  (1st, 3rd, 5th, ...)
        lsb = bits(2:2:end);    % even-indexed bits (2nd, 4th, 6th, ...)

        I = 2*msb - 1;          % map 0->-1, 1->+1
        Q = 2*lsb - 1;          % map 0->-1, 1->+1

        a = (I + 1j*Q) / sqrt(2);  % combine and normalize to unit energy

    otherwise
        error('M must be 2 (BPSK) or 4 (QPSK).')
end

end