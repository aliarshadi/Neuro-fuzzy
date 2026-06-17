function [centralPoint,centralScore,centralDistance,centralIndex] = ...
findParetoCentralPoint(population,score)
% findParetoCentralPoint finds the point with maximum distance to the
% extreme values of the Pareto front in the objective space.
%
%  Inputs           Description                                 Units/Range
% population       - Design values of the Pareto front               N/A
% score            - Objective values of the Pareto front            N/A
%
%  Outputs
% centralPoint     - Design values of the central point              N/A
% centralScore     - Objective values of the central point           N/A
% centralDistance  - All distances between extremes and the          N/A
%            central point in the objective space.
% centralIndex     - Index of the central point inside population   N/A
%
% Reference:
%
% See also:
%% CONSTANTS/INPUTS
designSize          = size(population,1);
objectiveSize       = size(score,1);
% Checks
if designSize ~= objectiveSize
  error('First dimension of the population and score must be equal.')
end
%% ALGORITHM
scoreSize    = size(score,2);
extremes_Min = zeros(scoreSize,scoreSize);
extremes_Max = zeros(scoreSize,scoreSize);
for i = 1:scoreSize % Find the extreme points of Pareto (objective space)
  [~,Min_Index]     = min(score(:,i));
  extremes_Min(i,:) = score(Min_Index,:);
  [~,Max_Index]     = max(score(:,i));
  extremes_Max(i,:) = score(Max_Index,:);
end
distance      = zeros(designSize,scoreSize);
distance_diff = zeros(designSize,1);
for i = 1:designSize % Find distance to each extreme (objective space)
  for j = 1:scoreSize
    distance(i,j) = (score(i,j)-extremes_Min(j,j)) / ...
      (extremes_Max(j,j)-extremes_Min(j,j));
  end
  distance_diff(i) = std(distance(i,:));
end
[~,index] = min(distance_diff);
%% OUTPUTS
centralIndex    = index;
centralPoint    = population(index,:);
centralScore    = score(index,:);
centralDistance = distance(index,:);
end
