package frc.robot.subsystems.vision;

/**
 * Vision IO simulation implementation. Returns no targets, so the drive subsystem relies solely on
 * odometry in sim. Extend this class to inject simulated AprilTag detections if needed.
 */
public class VisionIOSim implements VisionIO {
  // All inputs default to their zero/false values — no vision measurements injected in sim.
}
