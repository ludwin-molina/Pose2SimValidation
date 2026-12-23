function build_seated_model()
% Add table contact, floor contact, and a 3 kg right-shank cuff.

import org.opensim.modeling.*

studyDir = fileparts(fileparts(mfilename('fullpath')));
outDir = fullfile(studyDir, 'work', 'opensim');
scaledModel = fullfile(outDir, 'gait2392_scaled.osim');
movementIk = fullfile(outDir, 'movement_ik.mot');
seatedModel = fullfile(outDir, 'seated_gait2392.osim');
assert(isfile(scaledModel), 'Missing scaled model.');
assert(isfile(movementIk), 'Missing movement IK.');

model = Model(scaledModel);
model.setName('SeatedGait2392');
cs = model.updCoordinateSet();

ik = readMot(movementIk);
% Start from the first IK frame so Moco does not inherit a pose that
% already sits inside the contact planes.
for i = 1:numel(ik.names)
    coordName = ik.names{i};
    if strcmp(coordName, 'time') || ~cs.contains(coordName)
        continue
    end
    value = ik.data(1, i);
    if ~contains(coordName, {'_tx', '_ty', '_tz'})
        value = deg2rad(value);
    end
    cs.get(coordName).setDefaultValue(value);
    cs.get(coordName).setDefaultLocked(false);
end

radius = 0.035;
soleRadius = 0.030;
% Start in contact without penetration. A 0.5 mm gap stayed open for most
% of the trial once pelvis height was held, and the seat then carried no load.
clearance = 0.0;
seatStiffness = 8.0e4;
floorStiffness = 1.0e5;
seatDissipation = 2.5;
floorDissipation = 2.0;
muStatic = 0.6;
muDynamic = 0.45;
muViscous = 0.01;
vTransition = 0.1;

femur_r = model.getBodySet().get('femur_r');
femur_l = model.getBodySet().get('femur_l');
pelvis = model.getBodySet().get('pelvis');
calcn_r = model.getBodySet().get('calcn_r');
calcn_l = model.getBodySet().get('calcn_l');
toes_r = model.getBodySet().get('toes_r');
toes_l = model.getBodySet().get('toes_l');

% Femur Y is distal-negative. Posterior contact uses negative X.
% Distal thigh stations sit near the table edge and drop when the knee
% moves, so the seat contacts stay on the pelvis and the proximal thigh.
thighLocs = [ ...
    -0.040, -0.08,  0.020; ...
    -0.040, -0.16,  0.020];
pelvisLocs = [ ...
    -0.06, -0.12,  0.05; ...
    -0.06, -0.12, -0.05];
seatBodies = {};
seatNames = {};
seatLocs = [];
for k = 1:size(thighLocs, 1)
    seatBodies{end+1} = femur_r; %#ok<AGROW>
    seatNames{end+1} = sprintf('thigh_r_sph%02d', k); %#ok<AGROW>
    seatLocs(end+1, :) = thighLocs(k, :); %#ok<AGROW>
    seatBodies{end+1} = femur_l; %#ok<AGROW>
    seatNames{end+1} = sprintf('thigh_l_sph%02d', k); %#ok<AGROW>
    seatLocs(end+1, :) = thighLocs(k, :); %#ok<AGROW>
end
for p = 1:size(pelvisLocs, 1)
    seatBodies{end+1} = pelvis; %#ok<AGROW>
    seatNames{end+1} = sprintf('pelvis_sph%02d', p); %#ok<AGROW>
    seatLocs(end+1, :) = pelvisLocs(p, :); %#ok<AGROW>
end

floorBodies = {calcn_r, calcn_l, toes_r, toes_l};
floorNames = {'heel_r_sph', 'heel_l_sph', 'toe_r_sph', 'toe_l_sph'};
floorMarkers = {'RHeel', 'LHeel', 'RBigToe', 'LBigToe'};
floorLocs = zeros(4, 3);

% Place every seat sphere on one plane of the initial pose. Anatomical
% stations on a sloping thigh otherwise leave the pelvis floating and let
% the lowest sphere start the later penetrations.
state = realizeDefaultPose(model);
seatBottom = seatTargetBottom(seatBodies, state, seatLocs, radius);
for i = 1:numel(seatNames)
    state = realizeDefaultPose(model);
    seatLocs(i, :) = coplanarSphereLocation(model, state, seatBodies{i}, seatLocs(i, :), seatBottom + radius);
    addSphere(model, seatBodies{i}, seatNames{i}, radius, seatLocs(i, :));
end

% Heel and toe spheres sit on the sole. A sphere centered on the marker
% would hang below the floor and start the trial inside the contact plane.
% Each added sphere drops the System, so the pose is realized again first.
for i = 1:numel(floorNames)
    state = realizeDefaultPose(model);
    floorLocs(i, :) = soleSphereLocation(model, state, floorBodies{i}, floorMarkers{i}, soleRadius, clearance);
    addSphere(model, floorBodies{i}, floorNames{i}, soleRadius, floorLocs(i, :));
end

state = realizeDefaultPose(model);
seatBottoms = sphereBottoms(seatBodies, state, seatLocs, radius);
floorBottoms = sphereBottoms(floorBodies, state, floorLocs, soleRadius);

% Keep each plane under the initial pose. Dropping a plane to the deepest
% later frame opens a gap for most of the trial, and the chair or floor
% then stops supporting the body.
seatHeight = min(seatBottoms) - clearance;
floorHeight = min(floorBottoms) - clearance;

planeOri = Vec3(0, 0, -pi/2);
seatPlane = ContactHalfSpace(Vec3(0, seatHeight, 0), planeOri, model.getGround());
seatPlane.setName('seat_plane');
seatPlane.connectSocket_frame(model.getGround());
model.addContactGeometry(seatPlane);

floorPlane = ContactHalfSpace(Vec3(0, floorHeight, 0), planeOri, model.getGround());
floorPlane.setName('floor_plane');
floorPlane.connectSocket_frame(model.getGround());
model.addContactGeometry(floorPlane);

for i = 1:numel(seatNames)
    addContactForce(model, seatNames{i}, 'seat_plane', ['hc_' seatNames{i}], ...
        seatStiffness, seatDissipation, muStatic, muDynamic, muViscous, vTransition);
end
for i = 1:numel(floorNames)
    addContactForce(model, floorNames{i}, 'floor_plane', ['hc_' floorNames{i}], ...
        floorStiffness, floorDissipation, muStatic, muDynamic, muViscous, vTransition);
end

massShank = 3.0;
rWeight = 0.02;
LWeight = 0.12;
ILong = 0.5 * massShank * rWeight^2;
ITrans = (1/12) * massShank * (3 * rWeight^2 + LWeight^2);
shankWeight = Body('shank_weight', massShank, Vec3(0, 0, 0), Inertia(ITrans, ITrans, ILong, 0, 0, 0));
model.addBody(shankWeight);
tibia_r = model.getBodySet().get('tibia_r');
weldWeight = WeldJoint('weld_shank_weight', tibia_r, Vec3(0.03, -0.30, 0.00), Vec3(0, 0, 0), ...
    shankWeight, Vec3(0, 0, 0), Vec3(0, 0, 0));
model.addJoint(weldWeight);
vizWeight = Cylinder(rWeight, LWeight/2);
vizWeight.setName('shank_weight');
shankWeight.attachGeometry(vizWeight);

model.finalizeConnections();
model.initSystem();
model.print(seatedModel);

scan = scanTrajectory(model, ik, seatNames, floorNames, seatHeight, floorHeight, radius, soleRadius);
fid = fopen(fullfile(outDir, 'seat_height.txt'), 'w');
fprintf(fid, 'seat_height_m=%.6f\n', seatHeight);
fprintf(fid, 'floor_height_m=%.6f\n', floorHeight);
fprintf(fid, 'pelvis_ty_m=%.6f\n', cs.get('pelvis_ty').getDefaultValue());
fprintf(fid, 'seat_bottom_span_m=%.6f\n', max(seatBottoms) - min(seatBottoms));
fprintf(fid, 'floor_bottom_span_m=%.6f\n', max(floorBottoms) - min(floorBottoms));
fprintf(fid, 'initial_seat_penetration_m=%.6f\n', scan.seatInit);
fprintf(fid, 'initial_floor_penetration_m=%.6f\n', scan.floorInit);
fprintf(fid, 'max_seat_penetration_m=%.6f\n', scan.seatMax);
fprintf(fid, 'max_floor_penetration_m=%.6f\n', scan.floorMax);
fclose(fid);
fprintf(['Wrote %s with seat %.3f m, floor %.3f m, initial seat penetration %.2f mm, ', ...
    'max seat penetration %.2f mm, max floor penetration %.2f mm.\n'], ...
    seatedModel, seatHeight, floorHeight, scan.seatInit*1000, scan.seatMax*1000, scan.floorMax*1000);
end

function state = realizeDefaultPose(model)
cs = model.updCoordinateSet();
model.finalizeConnections();
state = model.initSystem();
for i = 0:cs.getSize()-1
    cs.get(i).setValue(state, cs.get(i).getDefaultValue());
end
model.realizePosition(state);
end

function bottoms = sphereBottoms(bodies, state, locations, radius)
bottoms = zeros(numel(bodies), 1);
for i = 1:numel(bodies)
    bottoms(i) = sphereBottomY(bodies{i}, state, locations(i, :), radius);
end
end

function y = sphereBottomY(body, state, location, radius)
import org.opensim.modeling.*
pos = body.findStationLocationInGround(state, Vec3(location(1), location(2), location(3)));
y = pos.get(1) - radius;
end

function addSphere(model, body, sphereName, radius, location)
import org.opensim.modeling.*
sphere = ContactSphere(radius, Vec3(location(1), location(2), location(3)), body);
sphere.setName(sphereName);
sphere.connectSocket_frame(body);
model.addContactGeometry(sphere);
end

function addContactForce(model, sphereName, planeName, forceName, ...
        stiffness, dissipation, muStatic, muDynamic, muViscous, vTransition)
import org.opensim.modeling.*
force = HuntCrossleyForce();
force.setName(forceName);
force.addGeometry(sphereName);
force.addGeometry(planeName);
force.setStiffness(stiffness);
force.setDissipation(dissipation);
force.setStaticFriction(muStatic);
force.setDynamicFriction(muDynamic);
force.setViscousFriction(muViscous);
force.setTransitionVelocity(vTransition);
model.addForce(force);
end

function bottom = seatTargetBottom(bodies, state, locations, radius)
bottoms = sphereBottoms(bodies, state, locations, radius);
bottom = median(bottoms);
end

function location = coplanarSphereLocation(model, state, body, guess, centerY)
import org.opensim.modeling.*
pos = body.findStationLocationInGround(state, Vec3(guess(1), guess(2), guess(3)));
center = Vec3(pos.get(0), centerY, pos.get(2));
local = model.getGround().findStationLocationInAnotherFrame(state, center, body);
location = [local.get(0), local.get(1), local.get(2)];
end

function location = soleSphereLocation(model, state, body, markerName, radius, clearance)
import org.opensim.modeling.*
marker = model.getMarkerSet().get(markerName);
markerPos = marker.getLocationInGround(state);
center = Vec3(markerPos.get(0), radius + clearance, markerPos.get(2));
local = model.getGround().findStationLocationInAnotherFrame(state, center, body);
location = [local.get(0), local.get(1), local.get(2)];
end

function scan = scanTrajectory(model, ik, seatNames, floorNames, seatHeight, floorHeight, radius, soleRadius)
import org.opensim.modeling.*
state = model.initSystem();
cs = model.updCoordinateSet();
n = size(ik.data, 1);
step = 1;
seatPen = [];
floorPen = [];
for r = 1:step:n
    for c = 1:numel(ik.names)
        name = ik.names{c};
        if strcmp(name, 'time') || ~cs.contains(name)
            continue
        end
        value = ik.data(r, c);
        if ~contains(name, {'_tx', '_ty', '_tz'})
            value = deg2rad(value);
        end
        cs.get(name).setValue(state, value);
    end
    model.realizePosition(state);
    seatPen(end+1) = maxSpherePenetration(model, state, seatNames, seatHeight); %#ok<AGROW>
    floorPen(end+1) = maxSpherePenetration(model, state, floorNames, floorHeight); %#ok<AGROW>
end
scan.seatInit = seatPen(1);
scan.floorInit = floorPen(1);
scan.seatMax = max(seatPen);
scan.floorMax = max(floorPen);
end

function pen = maxSpherePenetration(model, state, names, planeY)
import org.opensim.modeling.*
pen = -inf;
for i = 1:numel(names)
    sphere = ContactSphere.safeDownCast(model.getContactGeometrySet().get(names{i}));
    framePath = char(sphere.getSocket('frame').getConnecteePath());
    bodyName = framePath(find(framePath=='/', 1, 'last')+1:end);
    body = model.getBodySet().get(bodyName);
    pos = body.findStationLocationInGround(state, sphere.get_location());
    bottom = pos.get(1) - sphere.getRadius();
    pen = max(pen, planeY - bottom);
end
end

function ik = readMot(path)
txt = fileread(path);
lines = regexp(txt, '\r\n|\n|\r', 'split');
headerEnd = find(strcmpi(strtrim(lines), 'endheader'), 1);
assert(~isempty(headerEnd), 'No endheader in %s', path);
names = strsplit(strtrim(lines{headerEnd + 1}));
names = names(~cellfun(@isempty, names));
rows = {};
for i = headerEnd+2:numel(lines)
    row = strtrim(lines{i});
    if isempty(row)
        continue
    end
    rows{end+1} = sscanf(row, '%f')'; %#ok<AGROW>
end
ik.names = names;
ik.data = vertcat(rows{:});
end
