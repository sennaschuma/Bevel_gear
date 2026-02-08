function [I, RLE] = runindex(A, C)
% RUNINDEX - linear indices for each run in a vector (run length encoding)
%
%   For a vector V, I = RUNINDEX(V) returns a vector I of the same size as
%   V with linear indices per run within V. Runs are contiguous sequences
%   of one value for one or more consecutive elements in V.
%
%   Example:
%     % create a vector with four runs: 3x20, 2x4, 4x55, 1x999
%     V = [20 20 20  4  4 55 55 55 55 999]
%     I = runindex(V)
%     %   [ 1  2  3  1  2  1  2  3  4  1]
%
%    [I, RLE] = rundindex(V) also returns a run length encoding of V in
%    the N-by-3 array RLE. Each row is a run, with the value in the first
%    column, the start index in the second column, and the run length in
%    the third column. N is the number of runs.
%
%     V = [8 7 7 7 3 3 12 12 12 12]
%    [~, RLE] = runindex(V)
%    % RLE =
%    %      8     1     1
%    %      7     2     3
%    %      3     5     2
%    %     12     7     4
%
%    When given two input vectors U and C, V = runindex(U, C) decodes the
%    vectors U (values) and C (counts) into the vector V. V is the
%    concatenation of all values of U, where the k-th value U(k) is
%    repeated C(k) times. V is a sum(C)-by-1 column vector. When C(k) is 0,
%    U(k) is omitted from the vector.
%    [V, RLE] = runindex(U, C) returns the run-length encoding of V in RLE.
%
%    V = runindex([5 10 99], [2 1 3])
%    % V = [5 5 10 99 99 99]
%
%    Vin = [1 1 2 2 1 1 1]
%    [I, RLE] = runindex(Vin) % encoding
%    % I = [1 2 1 2 1 2 3]
%    Vout = runindex(RLE(:,1), RLE(:,3)) % decoding
%    % Vout equals Vin
% 
%    V = runindex([0 1 0 2], [2 3 1 4])
%    % V = [0 0 1 1 1 0 2 2 2 2]) ;
%
%    See also CUMSUM, DIFF, FIND
%
%    Notes
%    - This function is related to run-length encoding:
%      https://en.wikipedia.org/wiki/Run-length_encoding

% Version 3.0 (jan 2018)
% tested in Matlab 2015a, but should work in all versions
% (c) Jos van der Geest
% http://www.mathworks.nl/matlabcentral/fileexchange/authors/10584
% email: samelinoa@gmail.com

% History:
%   1.0 (mar 2016)
%   2.0 (mar 2016) - added run-length encoding
%   2.1 (mar 2017) - fixed some spelling errors
%                  - split reshape and cumsum line for coding clarity
%   3.0 (jan 2018) - added decoding
%   3.1 (feb 2019) - new image, small textual changes

narginchk(1,2) ;

if nargin==1
    % ENCODING - build encoding matrix from vector
    
    % where does V change, i.e., where does a new run start
    Q = [false ; diff(A(:)) ~= 0] ;
    Rstart = [1 ; find(Q)] ; % start indices of new run
    I = ones(size(Q)) ;
    % cumsum(I) will now increase from 1 to N (= number of elements in V)
    % Reset the positions where V changes (Q) by substracting the length of
    % the run before it.
    I(Q) = 1 - diff(Rstart) ;
    % Now we can apply cumsum
    I = cumsum(I) ;
    % Reshape so that I has the same size as V.
    I = reshape(I, size(A)) ;
    
    if nargout == 2
        % Run Length Encoding
        % [values  startindex  runlength]
        RLE = [reshape(A(Rstart), [], 1) Rstart diff([Rstart ; numel(A)+1])] ;
    end
    
else
    % DECODING - create vector from two vectors
    
    if numel(A) ~= numel(C)
        error('Decoding error: the two inputs should have the same number of elements.') ;
    end
    if any(C < 0 | C ~= fix(C))
        error('Decoding error: run lengths should be integers => 0.') ;
    end
   
    tf = C > 0 ; % omit run lengths of 0
    if any(tf)
        A = A(tf) ;
        C = C(tf) ;
        Rstart = cumsum(C(:)) ;     % starting positions of each run
        Idx(Rstart(end)) = 0 ;      % index
        
        Rstart = [1 ; 1+Rstart(1:end-1)] ;
        Idx(Rstart) = 1  ;
        I = A(cumsum(Idx)) ; % decoded vector
        
        if nargout == 2
            RLE = [A(:) Rstart(:) C(:)] ;
        end
    else
        % all runlengths were 0, return an empty vector
        I = [] ;
        RLE = [] ;
    end
    
end
