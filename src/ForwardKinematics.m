clear;
clc;
close all;

robot = loadrobot("frankaEmikaPanda", "DataFormat","row");
qHome = homeConfiguration(robot);


%Forward kinematic calculations
T = getTransform(robot, qHome, "panda_hand");
originalPosition = T(1:3, 4);
results = zeros(length(qHome), 4);

for i = 1:length(qHome)
    qTest = qHome;
    qTest(i) = qHome(i) + deg2rad(1);
    Tnew = getTransform(robot, qTest, "panda_hand");
    newPosition = Tnew(1:3, 4);
    displacement = (newPosition - originalPosition)*1000;
    distance = norm(displacement);
    results(i, 1:3) = displacement';
    results(i, 4) = distance;
end

resultsTable = array2table(results, 'VariableNames', {'X_Displacement_mm', 'Y_Displacement_mm', 'Z_Displacement_mm', 'Distance_mm'});
disp(resultsTable);
%End of forward kinematic calculations

