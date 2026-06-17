function plot = plotMembershipFunction (fisX, fisY, fisZ)
% plotMembershipFunction is a user-defined function. In generates the plots
% representation of the membership function for the three fuzzy controllers.

% Plot the membership functions for visualization Of X Axes
figure();
subplot(2,1,1);
plotmf(fisX, 'input', 1);  % Plot membership functions for Error
title('Error Membership Functions');
xlim([-1 1])

subplot(2,1,2);
plotmf(fisX, 'input', 2);  % Plot membership functions for Derivative Error
title('Derivative Error Membership Functions');
xlim([-1.5 1.5])

% Plot the membership functions for visualization Of Y Axes
figure();
subplot(2,1,1);
plotmf(fisY, 'input', 1);  % Plot membership functions for Error
title('Error Membership Functions');
xlim([-1 1])

subplot(2,1,2);
plotmf(fisY, 'input', 2);  % Plot membership functions for Derivative Error
title('Derivative Error Membership Functions');
xlim([-1.5 1.5])

% Plot the membership functions for visualization Of Z Axes
figure();
subplot(2,1,1);
plotmf(fisZ, 'input', 1);  % Plot membership functions for Error
title('Error Membership Functions');
xlim([-1 1])

subplot(2,1,2);
plotmf(fisZ, 'input', 2);  % Plot membership functions for Derivative Error
title('Derivative Error Membership Functions');
xlim([-1.5 1.5])


end