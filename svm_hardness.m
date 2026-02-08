% svm sample
% Load the built-in Iris dataset
load fisheriris

% meas is a 150x4 matrix of predictor variables:
%   (1) Sepal length
%   (2) Sepal width
%   (3) Petal length
%   (4) Petal width
% species is a 150x1 cell array of corresponding flower species:
%   {'setosa','versicolor','virginica'}

X = meas;           % Features
Y = species;        % Labels (categories)

% Optional: Let's only use a subset of features for demonstration
% e.g., the first two columns (Sepal length, Sepal width).
% X = meas(:,1:2); 
% Set random seed for reproducibility
rng('default');

% Randomly shuffle indices
N = size(X,1);
idx = randperm(N);

% Choose a 70–30 train/test split
trainRatio = 0.7;
Ntrain = round(trainRatio*N);

trainIdx = idx(1:Ntrain);
testIdx  = idx(Ntrain+1:end);

Xtrain = X(trainIdx,:);
Ytrain = Y(trainIdx);
Xtest  = X(testIdx,:);
Ytest  = Y(testIdx);

% 2) Define an SVM template (linear kernel)
t = templateSVM(...
    'KernelFunction', 'linear', ...
    'Standardize', true);

% 3) Train a multi-class SVM using fitcecoc
svmModel = fitcecoc(X, Y, 'Learners', t);
% % Train an SVM model
% svmModel = fitcsvm(...
%     Xtrain, Ytrain, ...
%     'KernelFunction', 'RBF', ...
%     'Standardize', true, ...
%     'ClassNames', {'setosa','versicolor','virginica'}); 

% Note: 'ClassNames' is optional if MATLAB can infer all labels from Ytrain.
% Predict labels on the test set
Ypred = predict(svmModel, Xtest);

% Compute accuracy
accuracy = mean(strcmp(Ypred, Ytest)) * 100;
fprintf('Test Accuracy: %.2f%%\n', accuracy);

% Confusion matrix
figure; 
confusionchart(Ytest, Ypred);
title('SVM Confusion Matrix');
