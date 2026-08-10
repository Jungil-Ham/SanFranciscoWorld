function result = run_sfw_tum(datasetPath, varargin)
%RUN_SFW_TUM  San Francisco world 3-DoF visual compass on a TUM-format sequence.
%
%   result = RUN_SFW_TUM(datasetPath) runs the drift-free 3-DoF visual compass on
%   an RGB-D sequence laid out in the TUM RGB-D format and returns the estimated
%   camera rotations. Nothing else has to be edited: no paths inside the source
%   tree, no experiment case numbers.
%
%   Expected layout of datasetPath
%   ------------------------------
%       <datasetPath>/
%           rgb/                    RGB frames (.png)
%           depth/                  16-bit depth frames (.png), registered to rgb
%           associations.txt        one line per frame:
%                                     <rgb_ts> rgb/<name>.png <depth_ts> depth/<name>.png
%           groundtruth.txt         OPTIONAL, TUM format:
%                                     <ts> tx ty tz qx qy qz qw
%
%   associations.txt is what the official TUM associate.py script produces:
%       python associate.py rgb.txt depth.txt > associations.txt
%   Lines starting with # are ignored. time_sync.txt is accepted as an alias.
%
%   Name-value options
%   ------------------
%       'K'           3x3 intrinsics of the RGB camera.
%                     Default [525 0 319.5; 0 525 239.5; 0 0 1] (TUM fr1/fr2).
%                     For fr3 use [535.4 0 320.1; 0 539.2 247.6; 0 0 1].
%       'DepthScale'  divisor turning raw depth into metres. Default 5000 (TUM).
%       'ImageSize'   [rows cols] of the RGB frames. Default [480 640].
%       'StartIndex'  first association line to use. Default 1.
%       'NumFrames'   how many frames to run. Default Inf (all of them).
%       'Visualize'   true to draw per-frame line clustering. Default false.
%
%   Returns a struct with fields
%       R_gc          3x3xN estimated camera-to-global rotations
%       timestamps    1xN RGB timestamps
%       rmd           1xN geodesic rotation error [deg], if ground truth exists
%       rmdMean       mean of rmd
%       rmdStd        standard deviation of rmd
%
%   Example
%   -------
%       result = run_sfw_tum('~/data/my_staircase');
%       fprintf('mean rotation error: %.3f deg\n', result.rmdMean);
%
%   Without groundtruth.txt the rotations are reported relative to the SFW frame
%   recovered from the first processed image, and rmd is left empty.
%
%   See also CALCRMD, LOAD_PARAM_LPIC.


%% resolve paths relative to this file, so the caller can be anywhere

here = fileparts(mfilename('fullpath'));
addpath(genpath(here));
addpath(fullfile(here, 'addon', 'lsd_1.6'));
addpath(fullfile(here, 'addon', 'lsd_1.6', 'Matlab'));
addpath(fullfile(here, 'MatlabProgressBar'));
addpath(fullfile(here, 'SF_core', 'utils'));   % last addpath wins on name clashes


%% options

p = inputParser;
p.addRequired('datasetPath', @(x) ischar(x) || isstring(x));
p.addParameter('K', [525.0, 0, 319.5; 0, 525.0, 239.5; 0, 0, 1], @(x) isequal(size(x), [3 3]));
p.addParameter('DepthScale', 5000, @(x) isscalar(x) && x > 0);
p.addParameter('ImageSize', [480, 640], @(x) numel(x) == 2);
p.addParameter('StartIndex', 1, @(x) isscalar(x) && x >= 1);
p.addParameter('NumFrames', Inf, @(x) isscalar(x) && x >= 1);
p.addParameter('Visualize', false, @(x) islogical(x) || isnumeric(x));
p.parse(datasetPath, varargin{:});
opt = p.Results;

datasetPath = char(datasetPath);
if (~isfolder(datasetPath))
    error('run_sfw_tum:noDataset', 'dataset folder not found: %s', datasetPath);
end


%% read associations.txt

assocFile = fullfile(datasetPath, 'associations.txt');
if (~isfile(assocFile))
    assocFile = fullfile(datasetPath, 'time_sync.txt');   % name used by the GIST-SFW release
end
if (~isfile(assocFile))
    error('run_sfw_tum:noAssociations', ...
        ['neither associations.txt nor time_sync.txt found in %s\n' ...
         'generate it with:  python associate.py rgb.txt depth.txt > associations.txt'], datasetPath);
end

fid = fopen(assocFile, 'r');
assoc = textscan(fid, '%f %s %f %s', 'CommentStyle', '#');
fclose(fid);

rgbTime = assoc{1}.';
rgbName = assoc{2}.';
depthName = assoc{4}.';

nAvailable = numel(rgbName);
if (nAvailable == 0)
    error('run_sfw_tum:emptyAssociations', '%s has no usable lines', assocFile);
end

startAt = opt.StartIndex;
M = min(opt.NumFrames, nAvailable - startAt + 1);
if (M < 2)
    error('run_sfw_tum:tooFewFrames', 'need at least 2 frames from index %d, found %d', startAt, M);
end
idxRange = startAt:(startAt + M - 1);

rgbTime = rgbTime(idxRange);
rgbName = rgbName(idxRange);
depthName = depthName(idxRange);


%% read groundtruth.txt if the sequence ships one

gtFile = fullfile(datasetPath, 'groundtruth.txt');
hasGroundTruth = isfile(gtFile);
R_gc_true = [];

if (hasGroundTruth)
    gt = readTumGroundTruth(gtFile);

    % nearest ground-truth sample for every RGB frame
    R_gc_true = zeros(3, 3, M);
    for k = 1:M
        [~, nearest] = min(abs(gt.time - rgbTime(k)));
        R_gc_true(:,:,k) = q2r(gt.q_gc(:, nearest));
    end
    fprintf('ground truth: %d poses read from groundtruth.txt\n', numel(gt.time));
else
    fprintf('ground truth: none (groundtruth.txt absent), reporting rotation w.r.t. the first frame\n');
end


%% camera model
%  TUM depth is registered to the RGB frame and shares its resolution, so the
%  depth intrinsics KD are the RGB intrinsics and both scale factors are 1.

optsLPIC = load_param_LPIC;
optsLPIC.startIdx = 1;

cam = struct();
cam.K = opt.K;
cam.KD = opt.K;
cam.k1 = 0; cam.k2 = 0; cam.p1 = 0; cam.p2 = 0; cam.p3 = 0;
cam.Ratio = 1;
cam.dRatio = 1;
cam.Rows = opt.ImageSize(1);   cam.Cols = opt.ImageSize(2);
cam.nRows = opt.ImageSize(1);  cam.nCols = opt.ImageSize(2);
cam.dRows = opt.ImageSize(1);  cam.dCols = opt.ImageSize(2);
cam.scaleFactor = opt.DepthScale;

K_pyramid = zeros(3, 3, optsLPIC.imagePyramidLevel);
K_pyramid(:,:,1) = cam.K;
for k = 2:optsLPIC.imagePyramidLevel
    K_pyramid(:,:,k) = downsampleKmatrix(K_pyramid(:,:,k-1));
end
cam.K_pyramid = K_pyramid;
cam.KD_pyramid = K_pyramid;


%% run the visual compass

R_gc_esti = zeros(3, 3, M);
if (hasGroundTruth)
    R_gc_first = R_gc_true(:,:,1);
else
    R_gc_first = eye(3);
end
R_gc_esti(:,:,1) = R_gc_first;

systemInited = false;
R_cM = [];  R_SLP = [];  pNV = [];

for imgIdx = 1:M

    imRgb = imread(fullfile(datasetPath, rgbName{imgIdx}));
    imDepthRaw = imread(fullfile(datasetPath, depthName{imgIdx}));

    if (size(imRgb, 3) == 3)
        imageCurForLine = rgb2gray(imRgb);
    else
        imageCurForLine = imRgb;
        imRgb = repmat(imRgb, [1 1 3]);
    end
    depthCur = double(imDepthRaw) / cam.scaleFactor;

    [lines, ~] = lsdf(double(imageCurForLine), optsLPIC.lineLength^2);
    lines = extractUniqueLines(lines, cam);
    [imagePyr, depthPyr] = getImgPyramid(imRgb, depthCur, optsLPIC.imagePyramidLevel);

    if (~systemInited)
        [R_cM, R_SLP, pNV] = seekSanFranciscoWorld_Rotation( ...
            imageCurForLine, imagePyr, depthPyr, lines, cam, optsLPIC);
        R_gM = R_gc_first * R_cM(:,1:3);
        systemInited = true;
        continue;
    end

    if (optsLPIC.LShaped == 0)
        [R_cM, R_SLP, ~, pNV] = trackSanFranciscoWorld_2( ...
            R_cM, pNV, R_SLP, imageCurForLine, imagePyr, depthPyr, lines, cam, optsLPIC, imgIdx);
    else
        [R_cM, R_SLP, ~, pNV] = trackSanFranciscoWorld_LShaped( ...
            R_cM, pNV, R_SLP, imageCurForLine, imagePyr, depthPyr, lines, cam, optsLPIC, imgIdx);
    end

    % re-orthonormalize before inverting, the tracked axes drift off SO(3)
    [U, ~, V] = svd([R_cM(:,1), R_cM(:,2), R_cM(:,3)]);
    R_cM = U * V';
    R_gc_esti(:,:,imgIdx) = R_gM * R_cM.';

    if (opt.Visualize)
        fprintf('frame %d / %d\n', imgIdx, M);
    end
end


%% report

result = struct();
result.R_gc = R_gc_esti;
result.timestamps = rgbTime;
result.rmd = [];
result.rmdMean = [];
result.rmdStd = [];

if (hasGroundTruth)
    [rmdMean, rmd] = calcRMD(R_gc_esti, R_gc_true);
    result.rmd = rmd;
    result.rmdMean = rmdMean;
    result.rmdStd = std(rmd);
    fprintf('\nframes: %d\n', M);
    fprintf('mean rotation error [deg]: %f\n', rmdMean);
    fprintf('std  rotation error [deg]: %f\n', std(rmd));
else
    fprintf('\nframes: %d (no ground truth, rotation error not computed)\n', M);
end

end


function gt = readTumGroundTruth(gtFile)
%READTUMGROUNDTRUTH  parse a TUM groundtruth.txt, tolerating any number of # headers.

fid = fopen(gtFile, 'r');
data = textscan(fid, '%f %f %f %f %f %f %f %f', 'CommentStyle', '#');
fclose(fid);

gt.time = data{1}.';
gt.p_gc = [data{2}.'; data{3}.'; data{4}.'];

% TUM stores qx qy qz qw; q2r expects qw first
gt.q_gc = [data{8}.'; data{5}.'; data{6}.'; data{7}.'];

end
