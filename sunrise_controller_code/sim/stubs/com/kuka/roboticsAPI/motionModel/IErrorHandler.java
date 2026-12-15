package com.kuka.roboticsAPI.motionModel;
public interface IErrorHandler {
    ErrorHandlingAction handleError(com.kuka.roboticsAPI.deviceModel.Device device, IMotionContainer failedContainer,
                                    java.util.List<IMotionContainer> canceledContainers);
}
