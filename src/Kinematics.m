clear;
clc;
close all;

robot = loadrobot("frankaEmikaPanda", "DataFormat","row");
qHome = homeConfiguration(robot);

%Change in hand position for 1 degree rotation in each joint)
T = getTransform(robot, qHome, "panda_hand");
originalPosition = T(1:3, 4);
results = zeros(7, 4);
angleChange = deg2rad(pi);

for i = 1:7
    qTest = qHome;
    qTest(i) = qHome(i) + angleChange;
    Tnew = getTransform(robot, qTest, "panda_hand");
    newPosition = Tnew(1:3, 4);
    displacement = (newPosition - originalPosition)*1000;
    distance = norm(displacement);
    results(i, 1:3) = displacement';
    results(i, 4) = distance;
end

resultsTable = array2table(results, 'VariableNames', {'X_Displacement_mm', 'Y_Displacement_mm', 'Z_Displacement_mm', 'Distance_mm'}, 'RowNames', {'Joint1', 'Joint2', 'Joint3', 'Joint4', 'Joint5', 'Joint6', 'Joint7'});
disp("Change in hand position for 1 degree rotation in each joint (in mm):");
disp(resultsTable);
%End of change in hand position for 1 degree rotation in each joint)

%Jacobian matrix calculation
J = results(1:7, 1:3)' / angleChange;
JacobianTable = array2table(J, 'VariableNames', {'Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6', 'Joint 7'}, 'RowNames', {'X', 'Y', 'Z'});
disp("Jacobian matrix (in mm/rad):");
disp(JacobianTable);

jointChanges = deg2rad([2; 3; 0; 0; 0; 0; 0]);
predictedDisplacement = J * jointChanges;
disp(predictedDisplacement);

qTest = qHome;
qTest(1:7) = qHome(1:7) + jointChanges';
Tnew = getTransform(robot, qTest, "panda_hand");
actualDisplacement = (Tnew(1:3,4) - originalPosition) * 1000;
disp(actualDisplacement);

predictionError = norm(actualDisplacement - predictedDisplacement);
disp(predictionError) 
%End of Jacobian matrix calculation

%Moores-Penrose pseudoinverse calculation
targetPosition = [0.05; 0.05; 0.05];
positionError = (targetPosition - originalPosition)*1000;
jointChanges = pinv(J) * positionError;