clc;
clear;
close all;
%%
%[text] ## PARAMETERS
dt = 0.1;
T = 40;
t = 0:dt:T;

safe_distance = 25;

our_speed = 20;
front_speed = 15;
left_speed = 18;
right_speed = 16;
%%
%[text] ## INITIAL POSITIONS
our_pos = 0;
front_pos = 70;
left_pos = 40;
right_pos = 55;

lane_left = 3;
lane_center = 0;
lane_right = -3;
%%
%[text] ## FIGURE
figure
axis([-50 150 -6 6])
grid on
hold on
title('Autonomous Driving Simulation with LiDAR')

xlabel('Road Distance')
%%
%[text] ## ROAD LANES
plot([-100 200],[lane_left lane_left],'k--')
plot([-100 200],[lane_center lane_center],'k')
plot([-100 200],[lane_right lane_right],'k--')
%%
%[text] ## VEHICLES
our_car = rectangle('Position',[our_pos lane_center 5 2],'FaceColor','blue');

front_car = rectangle('Position',[front_pos lane_center 5 2],'FaceColor','red');

left_car = rectangle('Position',[left_pos lane_left 5 2],'FaceColor','green');

right_car = rectangle('Position',[right_pos lane_right 5 2],'FaceColor','magenta');
%%
%[text] ## LIDAR SETUP
lidar_radius = 25;
theta = 0;

lidar_beam = plot([0 0],[0 0],'r','LineWidth',2);
%%
%[text] ## CAMERA IMAGE WINDOW
figure(2)
cam_ax = axes;
%%
%[text] ## MAIN LOOP
for i=1:length(t)
%%
%[text] ## MOVE OTHER VEHICLES
front_pos = front_pos + front_speed*dt;
left_pos = left_pos + left_speed*dt;
right_pos = right_pos + right_speed*dt;
%%
%[text] ## RADAR DISTANCE
distance_front = front_pos - our_pos;
%%
%[text] ## ADAPTIVE CRUISE CONTROL
if distance_front < safe_distance
    our_speed = our_speed - 0.4;
else
    our_speed = our_speed + 0.2;
end

our_speed = max(5,min(30,our_speed));
%%
%[text] ## UPDATE OUR POSITION
our_pos = our_pos + our_speed*dt;
%%
%[text] ## UPDATE CAR GRAPHICS
set(our_car,'Position',[our_pos lane_center 5 2])
set(front_car,'Position',[front_pos lane_center 5 2])
set(left_car,'Position',[left_pos lane_left 5 2])
set(right_car,'Position',[right_pos lane_right 5 2])

xlim([our_pos-40 our_pos+100])
%%
%[text] ## LIDAR ROTATION
theta = theta + 10;
angle = deg2rad(theta);

x_end = our_pos + lidar_radius*cos(angle);
y_end = lane_center + lidar_radius*sin(angle);

set(lidar_beam,'XData',[our_pos x_end],'YData',[lane_center y_end])
%%
%[text] ## LIDAR OBJECT DETECTION
cars = [
front_pos lane_center
left_pos lane_left
right_pos lane_right
];

for k=1:3

dist = sqrt((cars(k,1)-our_pos)^2 + (cars(k,2)-lane_center)^2);

if dist < lidar_radius

plot(cars(k,1),cars(k,2),'ro','MarkerSize',8,'LineWidth',2)

end

end
%%
%[text] ## CAMERA IMAGE (SIMPLE IMAGE PROCESSING)
img = zeros(200,300);

car_pixel = round(150 + (front_pos-our_pos));

if car_pixel>0 && car_pixel<300
img(90:110,car_pixel:car_pixel+10)=255;
end

imshow(uint8(img),'Parent',cam_ax)
%%
%[text] ## SIMPLE VEHICLE DETECTION
bw = img>200;

stats = regionprops(bw,'BoundingBox');

hold(cam_ax,'on')

for s=1:length(stats)

rectangle(cam_ax,'Position',stats(s).BoundingBox,'EdgeColor','r','LineWidth',2)

end

hold(cam_ax,'off')

drawnow
pause(0.03)

end

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
