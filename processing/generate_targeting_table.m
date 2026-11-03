function rows = generate_targeting_table(calibration_file, targeting_directory, output_file, positions, angles, algorithm, max_errors)
% Generate a headerless 1-V/m backend CSV with the existing targeting algorithms.
% max_errors = [maximum location error in mm, maximum direction error in deg].
% Small position/angle subsets are previews, not complete backend lookup tables.
if nargin < 7
    max_errors = [0.5, 5];
end
validateattributes(positions, {'numeric'}, {'vector','nonempty','integer','finite','>=',-18,'<=',18});
validateattributes(angles, {'numeric'}, {'vector','nonempty','integer','finite','>=',0,'<=',359});
validateattributes(max_errors, {'numeric'}, {'vector','numel',2,'positive','finite'});
assert(ismember(string(algorithm), ["GA", "LSQ"]), 'Algorithm must be GA or LSQ.');
assert(numel(unique(positions)) == numel(positions) && numel(unique(angles)) == numel(angles), 'Duplicate target coordinates.');
output_file = char(output_file);
report_file = [output_file '.errors.csv'];
assert(~isfile(output_file) && ~isfile(report_file), 'Refusing to overwrite an existing table or error report.');
addpath(genpath(targeting_directory));
assert(exist('calculate_targeting_error', 'file') == 2, 'Targeting repository was not found.');
data = load(calibration_file);
assert(all(isfield(data, {'pos','fieldData','load_voltage','channels','radius_m'})), 'Incomplete calibration.');
assert(isequal(double(data.channels(:).'), 0:4), 'This backend requires exactly channels 0,1,2,3,4 in order.');
validateattributes(data.pos, {'numeric'}, {'2d','ncols',3,'finite','real'});
assert(isequal(size(data.fieldData), [size(data.pos,1),3,5]) && all(isfinite(data.fieldData(:))) && isreal(data.fieldData), 'Invalid fieldData dimensions or values.');
validateattributes(data.load_voltage, {'numeric'}, {'scalar','positive','finite'});
validateattributes(data.radius_m, {'numeric'}, {'scalar','positive','finite'});
assert(all(abs(vecnorm(data.pos,2,2) - data.radius_m) < 1e-9), 'Positions do not match the recorded physical radius.');
if strcmp(algorithm, 'GA')
    assert(exist('ga','file') ~= 0, 'GA requires the MATLAB Global Optimization Toolbox.');
else
    assert(exist('lmk_xyz2rtp','file') ~= 0 && exist('tmslib_build_LFM_sphere','file') ~= 0, 'LSQ requires the tmslib/lmk dependencies on the MATLAB path.');
end
[x,y,a] = ndgrid(positions, positions, angles);
targets = [x(:), y(:), a(:)];
rows = nan(size(targets,1),8);
errors = nan(size(targets,1),2);
messages = strings(size(targets,1),1);
% Reject requests outside measured coverage rather than extrapolating a coil map.
hull = convhull(data.pos(:,1), data.pos(:,2));
r = double(data.radius_m);
% Normalize geometry for the existing 70-mm algorithms; field values stay in measured V/m.
geometry_scale = 0.07 / r;
normalized = data;
normalized.pos = data.pos * geometry_scale;
target_points = [r*cos(targets(:,2)/1000/r).*sin(targets(:,1)/1000/r), r*sin(targets(:,2)/1000/r)];
assert(all(inpolygon(target_points(:,1),target_points(:,2),data.pos(hull,1),data.pos(hull,2))), 'Some targets lie outside measured coverage.');
for i = 1:size(targets,1)
    target = targets(i,:);
    normalized_target = [target(1:2) * geometry_scale, target(3)];
    try
        if strcmp(algorithm, 'GA')
            weights = optimize_weights_sphere_ga(normalized_target, normalized.pos, data.fieldData, 'Objective','minEnergy', 'StimMetric','centroid', 'FailSafe',0);
        else
            weights = least_squares_weights(target, data, normalized, geometry_scale);
        end
        weights = weights(:).';
        assert(numel(weights) == 5 && all(isfinite(weights)), 'Invalid coil weights.');
        field = sum(data.fieldData .* reshape(weights,1,1,5),3);
        peak = max(vecnorm(field,2,2));
        assert(isfinite(peak) && peak > 0, 'Zero or invalid combined field.');
        voltages = double(data.load_voltage) * weights / peak;
        err = calculate_targeting_error(normalized_target, normalized, weights, 0.95);
        err.location = err.location / geometry_scale;
        errors(i,:) = [err.location, err.angle];
        [~,peak_index] = max(vecnorm(field,2,2));
        surface_z = sqrt(r^2 - sum(target_points(i,:).^2));
        assert(norm(data.pos(peak_index,:) - [target_points(i,:),surface_z]) <= 0.005, 'Field maximum is more than 5 mm from the target.');
        assert(all(isfinite(errors(i,:))), 'Invalid targeting errors.');
        rows(i,:) = [target,voltages];
    catch exception
        messages(i) = string(exception.message);
    end
    if mod(i,50) == 0 || i == size(targets,1)
        fprintf('%s: %d/%d targets\n', algorithm, i, size(targets,1));
    end
end
passed = all(isfinite(rows),2) & all(isfinite(errors),2) & errors(:,1) <= max_errors(1) & errors(:,2) <= max_errors(2);
report = array2table([targets,errors], 'VariableNames', {'x','y','angle','location_error_mm','direction_error_deg'});
report.passed = passed;
report.message = messages;
writetable(report, report_file);
assert(all(passed), 'Some targets failed validation. Only the error report was written; no backend CSV was published.');
assert(~isfile(output_file), 'Output was created by another process; refusing to overwrite it.');
writematrix(rows, output_file, 'Delimiter', ',');
fprintf('Saved %s: signed capacitor volts per 1 V/m, without a header.\n', output_file);
if ~isequal(sort(positions(:)), (-18:18).') || ~isequal(sort(angles(:)), (0:359).')
    fprintf('PREVIEW ONLY: the current backend needs all 492840 target combinations per algorithm.\n');
end
end

function weights = least_squares_weights(target, data, normalized, geometry_scale)
% Reuse the original LSQ reference model and correction, with the actual measured radius.
cortex.p = data.pos;
cortex.e = delaunay(data.pos(:,1),data.pos(:,2));
cortex.nop = size(data.pos,1);
cortex.noe = size(cortex.e,1);
cortex.radius = double(data.radius_m);
reference = generate_target([target(1:2),deg2rad(target(3))],cortex);
[~,basis] = lmk_xyz2rtp(data.pos);
matrix = zeros(2*cortex.nop,5);
fields = cell(1,5);
for coil = 1:5
    fields{coil} = data.fieldData(:,:,coil);
    components = zeros(cortex.nop,2);
    for point = 1:cortex.nop
        components(point,:) = basis{point}(2:3,:) * fields{coil}(point,:).';
    end
    matrix(:,coil) = components(:);
end
weights = (matrix \ reference(:)).';
assert(all(isfinite(weights)) && max(abs(weights)) > 0, 'Invalid LSQ solution.');
weights = weights / max(abs(weights));
cortex.p = normalized.pos;
cortex.radius = 0.07;
xy = target(1:2) / 1000;
assert(sum(xy.^2) < data.radius_m^2, 'LSQ target is outside the sphere.');
correction_point = [xy,sqrt(data.radius_m^2-sum(xy.^2))] * geometry_scale;
correction = find_correction(weights, fields, cortex, correction_point);
weights = weights .* [correction(1),correction(1),1,1,correction(2)];
end
