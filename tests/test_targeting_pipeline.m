function test_targeting_pipeline(targeting_directory)
% Geometry and CSV contract checks; optimizer is stubbed, no hardware is used.
original_path = path;
cleanup_path = onCleanup(@() path(original_path));
addpath(fullfile(targeting_directory,'misc'), fullfile(targeting_directory,'least_square_targeting'));
for radius = [0.07, 0.075]
    xy = radius * [0,0; .1,0; -.1,0; 0,.1; 0,-.1];
    pos = [xy, sqrt(radius^2 - sum(xy.^2,2))];
    normalized_pos = pos * 0.07 / radius;
    [centroid,~] = calculate_centroid([1;.1;.1;.1;.1], normalized_pos, .95);
    centroid = centroid * radius / 0.07;
    assert(norm(centroid - [0,0,radius]) < 1e-12);
    cortex.p = normalized_pos;
    assert(norm(find_maxima_loc([1;.1;.1;.1;.1],cortex,true) * radius / 0.07 - centroid) < 1e-12);
    data.pos = normalized_pos;
    data.fieldData = zeros(5,3,5);
    data.fieldData(:,2,1) = [1;.1;.1;.1;.1];
    err = calculate_targeting_error([0,0,0],data,[1,0,0,0,0],.95);
    assert(err.location < 1e-9 && err.angle < 1e-9);
end
work = tempname;
mkdir(work);
cleanup_files = onCleanup(@() rmdir(work,'s'));
repository = fullfile(work,'optimizer_fixture');
mkdir(repository);
for name = {'calculate_targeting_error','calculate_centroid','calculate_vector_angle'}
    copyfile(fullfile(targeting_directory,'misc',[name{1} '.m']), repository);
end
write_fixture(fullfile(repository,'optimize_weights_sphere_ga.m'), sprintf('function w = optimize_weights_sphere_ga(varargin)\nw=[1,0,0,0,0];\nend\n'));
write_fixture(fullfile(repository,'ga.m'), sprintf('function ga(varargin)\nerror(''This test must not invoke the optimizer.'');\nend\n'));
data.pos = pos;
data.load_voltage = 20;
data.channels = 0:4;
data.radius_m = radius;
calibration = fullfile(work,'calibration.mat');
save(calibration,'-struct','data');
addpath(fullfile(fileparts(mfilename('fullpath')),'..','processing'));
output = fullfile(work,'preview_genetic.csv');
rows = generate_targeting_table(calibration,repository,output,0,0,'GA');
assert(isequal(size(rows),[1,8]));
assert(norm(readmatrix(output) - [0,0,0,20,0,0,0,0]) < 1e-10);
assert(startsWith(fileread(output),'0,0,0,'));
assert(isfile([output '.errors.csv']));
failed_output = fullfile(work,'failed.csv');
try
    generate_targeting_table(calibration,repository,failed_output,0,90,'GA');
    error('Expected validation failure.');
catch exception
    assert(contains(exception.message,'failed validation'));
end
assert(~isfile(failed_output) && isfile([failed_output '.errors.csv']));
% A full-rank toy LSQ model exercises the radius-aware matrix solve and correction bridge.
write_fixture(fullfile(repository,'lmk_xyz2rtp.m'), sprintf('function [rtp,basis] = lmk_xyz2rtp(p)\nrtp=[]; basis=repmat({eye(3)},size(p,1),1);\nend\n'));
write_fixture(fullfile(repository,'tmslib_build_LFM_sphere.m'), sprintf('function tmslib_build_LFM_sphere(varargin)\nerror(''Reference model is stubbed in this test.'');\nend\n'));
write_fixture(fullfile(repository,'generate_target.m'), sprintf('function lead = generate_target(target,cortex)\nassert(abs(cortex.radius-0.075)<1e-12); assert(norm(target)<1e-12);\nlead=[[1;.1;.1;.1;.1],zeros(5,1)];\nend\n'));
write_fixture(fullfile(repository,'find_correction.m'), sprintf('function c = find_correction(w,fields,cortex,p)\nassert(all(abs(vecnorm(cortex.p,2,2)-0.07)<1e-12)); assert(norm(p-[0,0,.07])<1e-12);\nc=[1,1];\nend\n'));
data.fieldData(:,2,2:5) = reshape(eye(5,4),5,1,4);
save(calibration,'-struct','data');
output_lsq = fullfile(work,'preview_least-squares.csv');
generate_targeting_table(calibration,repository,output_lsq,0,0,'LSQ');
assert(norm(readmatrix(output_lsq) - [0,0,0,20,0,0,0,0]) < 1e-9);
fprintf('MATLAB geometry, LSQ matrix, 1-V/m CSV and rejection checks passed (reference/optimizer fixtures).\n');
end

function write_fixture(filename, content)
file = fopen(filename,'w');
assert(file ~= -1);
cleanup = onCleanup(@() fclose(file));
fprintf(file,'%s',content);
end
