clear;
clc;
close all;

robot = loadrobot("frankaEmikaPanda", "DataFormat","row");
qHome = homeConfiguration(robot);

angleChange = 90;
time = 4;
fps = 30;
t = 0:1/fps:time;
trajectory = (angleChange/2) * (1 - cos(2*pi*t/time));

figure;
show(robot, qHome, "frames", "off");

%Environment settings
set(gcf, "color", [0.85 0.88 0.92]);
set(gca, 'Color', [0.75 0.80 0.85]);
axis equal;
xlim([-0.5 0.8]);
ylim([-0.5 0.8]);
zlim([-0.1 1]);
camzoom(2);
view(45, 30);
grid on;
box on;
camlight('headlight');
lighting gouraud;
axis manual;
%End of environment settings

for i = 1:length(trajectory)
    qNew = qHome;
    qNew(1) = qHome(1) + deg2rad(trajectory(i));
    show(robot, qNew, "PreservePlot", false, "Frames", "off", "FastUpdate", true);
    drawnow;
    pause(1/fps);
end

%Trajectory graph
figure;
plot(t, trajectory, "white", "LineWidth", 2);
xlabel("Time (seconds)");
ylabel("Anglular Displacement (degrees)");
title("Franka Panda - Joint 1 Trajectory");
%End of trajectory graph





