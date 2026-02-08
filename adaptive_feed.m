function [f_best, out] = adaptive_feed(simFun, Fmax, f_init, varargin)
%FIND_FEED_UNDER_PEAKFORCE  Maximize constant feed f s.t. max(F(t;f)) <= Fmax
%
%   [f_best, out] = find_feed_under_peakforce(simFun, Fmax, f_init, ...)
%
% Inputs
%   simFun : function handle, [t, F] = simFun(f)
%            - f is a scalar constant feed
%            - returns time vector t and force vector F for whole period
%   Fmax   : allowable peak force (scalar)
%   f_init : initial feed guess (scalar, >0)
%
% Name-value options
%   'fMin'        : lower bound to search (default: f_init*1e-3)
%   'fMax'        : upper bound cap (default: f_init*50)
%   'GrowFactor'  : expansion factor to find an infeasible upper bound (default: 1.5)
%   'TolRel'      : relative tolerance on feed (default: 1e-3 -> 0.1%)
%   'TolAbs'      : absolute tolerance on feed (default: 1e-6)
%   'MaxIter'     : max bisection iterations (default: 60)
%   'ForceMargin' : safety margin ratio (default: 0.00 -> uses (1-margin)*Fmax)
%   'Verbose'     : true/false (default: true)
%
% Output
%   f_best : maximum feasible feed found
%   out    : struct with diagnostic fields

p = inputParser;
p.addRequired('simFun', @(h) isa(h,'function_handle'));
p.addRequired('fMax',   @(x) isnumeric(x) && isscalar(x) && x>0);
p.addRequired('f_init', @(x) isnumeric(x) && isscalar(x) && x>0);

p.addParameter('fMin', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x>0));
p.addParameter('GrowFactor', 1.5, @(x) isnumeric(x) && isscalar(x) && x>1);% feed rate增长率
p.addParameter('TolRel', 1e-3, @(x) isnumeric(x) && isscalar(x) && x>0);
p.addParameter('TolAbs', 1e-6, @(x) isnumeric(x) && isscalar(x) && x>0);
p.addParameter('MaxIter', 60, @(x) isnumeric(x) && isscalar(x) && x>0);
p.addParameter('ForceMargin', 0.00, @(x) isnumeric(x) && isscalar(x) && x>=0 && x<1);
p.addParameter('Verbose', true, @(x) islogical(x) && isscalar(x));
p.parse(simFun, Fmax, f_init, varargin{:});
opt = p.Results;

Fcap = (1 - opt.ForceMargin) * Fmax;

% --- set initial bounds ---
if isempty(opt.fMin), fL = max(f_init*1e-3, realmin); else, fL = opt.fMin; end
if isempty(opt.fMax), fU_cap = f_init*50;            else, fU_cap = opt.fMax; end
assert(fL < fU_cap, 'fMin must be < fMax.');

% --- evaluate feasibility helper ---
    function [isOK, Fpeak, t, F] = check(f)
        [t, F] = simFun(f);
        Fpeak = max(F);
        isOK = (Fpeak <= Fcap);
    end

% --- ensure lower bound feasible (if not, no solution at all in range) ---
[okL, FpL, tL, FL] = check(fL);
if ~okL
    error('Even fMin is infeasible: fMin=%.6g gives peak force %.6g > cap %.6g. Reduce fMin or increase Fmax.', ...
          fL, FpL, Fcap);
end

% --- find an infeasible upper bound by growing from f_init ---
fU = min(max(f_init, fL), fU_cap);
[okU, FpU] = check(fU);

if okU
    % grow until infeasible or hit cap
    gf = opt.GrowFactor;
    while okU && fU < fU_cap
        fU_next = min(fU * gf, fU_cap);
        if fU_next == fU, break; end
        fU = fU_next;
        [okU, FpU] = check(fU);
        if opt.Verbose
            fprintf('[Grow] f=%.6g, peak=%.6g, cap=%.6g, ok=%d\n', fU, FpU, Fcap, okU);
        end
    end
end

if okU
    % Never found infeasible within cap; best is fU
    f_best = fU;
    [~, FpBest, tBest, FBest] = check(f_best);
    out = packOut(fL, fU, f_best, FpL, FpU, FpBest, Fcap, tBest, FBest, 0, true, 'Reached fMax without violating cap');
    return;
end

% Now we have bracket: fL feasible, fU infeasible
if opt.Verbose
    fprintf('[Bracket] feasible fL=%.6g (peak %.6g), infeasible fU=%.6g (peak %.6g), cap=%.6g\n', ...
        fL, FpL, fU, FpU, Fcap);
end

% --- bisection ---
iter = 0;
f_best = fL;
FpBest = FpL;
tBest = tL;
FBest = FL;

while iter < opt.MaxIter
    iter = iter + 1;
    fM = 0.5*(fL + fU);

    [okM, FpM, tM, FM] = check(fM);

    if opt.Verbose
        fprintf('[Bisect %02d] f=%.6g, peak=%.6g, ok=%d\n', iter, fM, FpM, okM);
    end

    if okM
        f_best = fM;
        FpBest = FpM;
        tBest = tM;
        FBest = FM;
        fL = fM;   % move feasible up
    else
        fU = fM;   % move infeasible down
    end

    % stopping criteria
    if (abs(fU - fL) <= max(opt.TolAbs, opt.TolRel*max(1, abs(f_best))))
        break;
    end
end

out = packOut(fL, fU, f_best, FpL, FpU, FpBest, Fcap, tBest, FBest, iter, true, 'Bisection completed');

end

function out = packOut(fL, fU, f_best, FpL, FpU, FpBest, Fcap, t, F, iter, ok, msg)
out = struct();
out.fL = fL; out.fU = fU;
out.f_best = f_best;
out.Fcap = Fcap;
out.Fpeak_best = FpBest;
out.Fpeak_fL = FpL;
out.Fpeak_fU = FpU;
out.iter = iter;
out.isFeasible = ok && (FpBest <= Fcap*(1+1e-9));
out.message = msg;
out.t = t;
out.F = F;
end