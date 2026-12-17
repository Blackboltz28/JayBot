
package org.firstinspires.ftc.teamcode.tests.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.commands.drive.DriveRobotCentricCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeRunCommand;
import org.firstinspires.ftc.teamcode.commands.transfer.TransferRunCommand;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveSubsystemBase;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;

@Config
@TeleOp(name = "HardwareTest:DualFlywheelTest")
public class DualFlywheelTest extends OpMode {

    private DcMotorEx upper;
    private DcMotorEx lower;

    private TransferSubsystem transfer;
    private IntakeSubsystem intake;
    private DriveSubsystemBase drivetrain;

    private DriveRobotCentricCommand driveCommand;
    private TransferRunCommand transferCommand;
    private IntakeRunCommand intakeCommand;

    // =====================================================
    // CONTROLLER CONFIGURATION
    // =====================================================

    public static double velocity = 0;

    public static double kp = 0.002;
    public static double ki = 0.0;
    public static double kd = 0.0;
    public static double kf = 0.000421875;

    // Velocity measurement filter.
    public static double FILTER_TAU = 0.05;

    // Derivative filter.
    public static double DERIVATIVE_TAU = 0.04;

    // Maximum accumulated error.
    public static double MAX_INTEGRAL = 100000;

    // =====================================================
    // ADAPTIVE TUNING CONFIGURATION
    // =====================================================

    public static boolean autoTuneEnabled = false;

    public static double desiredTimeConstant = 0.5;

    public static double forgettingFactor = 0.995;

    public static double adaptationInterval = 0.1;

    public static int minModelSamples = 100;

    public static double maxKp = 0.005;
    public static double maxKf = 0.005;

    public static double gainSmoothing = 0.05;

    // Maximum permitted gain change per second.
    public static double maxGainChangePerSecond = 0.0005;

    // =====================================================
    // VELOCITY MEASUREMENT
    // =====================================================

    private double currentVelocity = 0;
    private double rawVelocity = 0;

    private double lastPosition = 0;
    private long lastTime = 0;

    private double previousVelocity = 0;

    // =====================================================
    // PIDF STATE
    // =====================================================

    private double integralError = 0;

    private double derivativeError = 0;

    private double lastAppliedPower = 0;

    // =====================================================
    // RLS INTERVAL ACCUMULATION
    // =====================================================

    private double estimatorStartVelocity = 0;

    private double estimatorElapsed = 0;

    private double voltageTimeSum = 0;

    private double lastBatteryVoltage = 12.0;

    private boolean modelUpdated = false;

    // =====================================================
    // TELEMETRY
    // =====================================================

    private double acceleration = 0;

    private double modelAlpha = 0;
    private double modelBeta = 0;

    private double modelResidual = 0;

    private boolean modelReliable = false;

    private double candidateKp = 0;
    private double candidateKf = 0;

    private final FlywheelEstimator estimator =
            new FlywheelEstimator();

    // =====================================================
    // INITIALIZATION
    // =====================================================

    @Override
    public void init() {

        drivetrain = new MecanumDriveSubsystem(hardwareMap);

        transfer = new TransferSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);

        upper = hardwareMap.get(DcMotorEx.class, "upper");
        lower = hardwareMap.get(DcMotorEx.class, "lower");

        upper.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        upper.setDirection(DcMotorSimple.Direction.FORWARD);
        lower.setDirection(DcMotorSimple.Direction.REVERSE);

        upper.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        lower.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        // Construct commands once instead of creating
        // new command objects every loop.

        driveCommand = new DriveRobotCentricCommand(
                drivetrain,
                () -> gamepad1.left_stick_y,
                () -> -gamepad1.right_stick_x,
                () -> -gamepad1.left_stick_x
        );

        transferCommand = new TransferRunCommand(
                transfer,
                () -> gamepad1.right_trigger
        );

        intakeCommand = new IntakeRunCommand(
                intake,
                () -> gamepad1.left_trigger
        );

        lastTime = System.nanoTime();

        lastPosition = upper.getCurrentPosition();

        estimatorStartVelocity = 0;

        previousVelocity = 0;

        telemetry.addLine("Flywheel controller initialized");
        telemetry.update();
    }

    // =====================================================
    // MAIN LOOP
    // =====================================================

    @Override
    public void loop() {

        // -------------------------------------------------
        // 1. Run drivetrain / intake / transfer commands
        // -------------------------------------------------

        CommandScheduler scheduler =
                CommandScheduler.getInstance();

        scheduler.schedule(driveCommand);

        if (gamepad1.right_trigger > 0.5) {
            scheduler.schedule(transferCommand);
        }

        if (gamepad1.left_trigger > 0.5) {
            scheduler.schedule(intakeCommand);
        }

        scheduler.run();

        // -------------------------------------------------
        // 2. Measure elapsed time
        // -------------------------------------------------

        long now = System.nanoTime();

        double dt = (now - lastTime) * 1e-9;

        if (dt <= 0 || dt > 0.25) {

            lastTime = now;
            lastPosition = upper.getCurrentPosition();

            previousVelocity = currentVelocity;
            derivativeError = 0;

            return;
        }

        // -------------------------------------------------
        // 3. Encoder velocity measurement
        // -------------------------------------------------

        int position = upper.getCurrentPosition();

        rawVelocity =
                (position - lastPosition) / dt;

        lastPosition = position;
        lastTime = now;

        // -------------------------------------------------
        // 4. Time-dependent low-pass filter
        // -------------------------------------------------

        double filterTau = Math.max(
                0.001,
                FILTER_TAU
        );

        double filterAlpha =
                Math.exp(-dt / filterTau);

        currentVelocity =
                filterAlpha * currentVelocity
                        + (1.0 - filterAlpha) * rawVelocity;

        // -------------------------------------------------
        // 5. Acceleration and derivative estimation
        // -------------------------------------------------

        acceleration =
                (currentVelocity - previousVelocity) / dt;

        // Derivative on measurement:
        //
        // d(error)/dt = -d(measuredVelocity)/dt
        //
        // This avoids derivative kick when the target changes.

        double rawDerivative = -acceleration;

        double derivativeTau = Math.max(
                0.001,
                DERIVATIVE_TAU
        );

        double derivativeAlpha =
                Math.exp(-dt / derivativeTau);

        derivativeError =
                derivativeAlpha * derivativeError
                        + (1.0 - derivativeAlpha) * rawDerivative;

        previousVelocity = currentVelocity;

        // -------------------------------------------------
        // 6. Battery voltage
        // -------------------------------------------------

        double batteryVoltage = getBatteryVoltage();

        // -------------------------------------------------
        // 7. RLS input accumulation
        // -------------------------------------------------

        // lastAppliedPower and lastBatteryVoltage describe
        // the motor command applied during the interval
        // that just elapsed.

        double appliedVoltage =
                lastAppliedPower * lastBatteryVoltage;

        estimatorElapsed += dt;

        voltageTimeSum += appliedVoltage * dt;

        // Do not identify the ordinary plant dynamics
        // while feeding balls.

        boolean feeding =
                gamepad1.right_trigger > 0.5
                        || gamepad1.left_trigger > 0.5;

        modelUpdated = false;

        if (feeding) {

            // Discard the disturbed identification interval.

            estimatorStartVelocity = currentVelocity;
            estimatorElapsed = 0;
            voltageTimeSum = 0;

        } else if (estimatorElapsed >= adaptationInterval) {

            double averageVoltage =
                    voltageTimeSum / estimatorElapsed;

            estimator.update(
                    estimatorStartVelocity,
                    currentVelocity,
                    averageVoltage,
                    estimatorElapsed
            );

            estimatorStartVelocity = currentVelocity;

            estimatorElapsed = 0;
            voltageTimeSum = 0;

            modelAlpha = estimator.getAlpha();
            modelBeta = estimator.getBeta();

            modelResidual = estimator.getResidual();

            modelReliable = estimator.isReliable(
                    minModelSamples
            );

            modelUpdated = true;
        }

        // -------------------------------------------------
        // 8. Adaptive gain calculation
        // -------------------------------------------------

        // Only recalculate gains after receiving a new
        // RLS model update.

        if (autoTuneEnabled
                && modelUpdated
                && modelReliable
                && batteryVoltage > 1
                && desiredTimeConstant > 0.05) {

            double betaVoltage =
                    modelBeta * batteryVoltage;

            if (modelAlpha < 0 && betaVoltage > 0) {

                double desiredPole =
                        -1.0 / desiredTimeConstant;

                // Feedforward gain:
                //
                // kF = -alpha / (beta * battery voltage)

                candidateKf =
                        -modelAlpha / betaVoltage;

                // Proportional gain with fixed derivative gain:
                //
                // p = (alpha - beta*Vbat*kP)
                //     / (1 + beta*Vbat*kD)

                candidateKp =
                        (
                                modelAlpha
                                        - desiredPole
                                        * (1.0 + betaVoltage * kd)
                        ) / betaVoltage;

                boolean validGains =
                        Double.isFinite(candidateKp)
                                && Double.isFinite(candidateKf)
                                && candidateKp >= 0
                                && candidateKf >= 0
                                && candidateKp <= maxKp
                                && candidateKf <= maxKf;

                if (validGains) {

                    double smoothing = Math.max(
                            0.001,
                            Math.min(1.0, gainSmoothing)
                    );

                    double maxChange =
                            Math.max(
                                    0,
                                    maxGainChangePerSecond
                            ) * adaptationInterval;

                    double kpDifference =
                            smoothing * (candidateKp - kp);

                    double kfDifference =
                            smoothing * (candidateKf - kf);

                    kp += clamp(
                            kpDifference,
                            -maxChange,
                            maxChange
                    );

                    kf += clamp(
                            kfDifference,
                            -maxChange,
                            maxChange
                    );
                }
            }
        }

        // -------------------------------------------------
        // 9. PIDF controller
        // -------------------------------------------------

        double error = velocity - currentVelocity;

        // Calculate proposed integral.

        double proposedIntegral =
                integralError + error * dt;

        proposedIntegral = clamp(
                proposedIntegral,
                -MAX_INTEGRAL,
                MAX_INTEGRAL
        );

        // Calculate output with proposed integral.

        double proposedOutput =
                kf * velocity
                        + kp * error
                        + ki * proposedIntegral
                        + kd * derivativeError;

        // Conditional integration anti-windup.
        //
        // Do not accumulate additional error when the
        // output is saturated in the same direction.

        boolean saturatedHigh =
                proposedOutput > 1.0 && error > 0;

        boolean saturatedLow =
                proposedOutput < 0.0 && error < 0;

        if (!saturatedHigh && !saturatedLow) {
            integralError = proposedIntegral;
        }

        // Recalculate using the accepted integral.

        double power =
                kf * velocity
                        + kp * error
                        + ki * integralError
                        + kd * derivativeError;

        // Zero target: stop the flywheel and clear integral.

        if (velocity <= 0) {

            power = 0;
            integralError = 0;
            derivativeError = 0;
        }

        // Motor power limits.

        power = clamp(power, 0, 1);

        // -------------------------------------------------
        // 10. Apply motor output
        // -------------------------------------------------

        upper.setPower(power);
        lower.setPower(power);

        lastAppliedPower = power;
        lastBatteryVoltage = batteryVoltage;

        // -------------------------------------------------
        // 11. Telemetry
        // -------------------------------------------------

        telemetry.addLine("=== Flywheel ===");

        telemetry.addData("Target", velocity);
        telemetry.addData("Raw Velocity", rawVelocity);
        telemetry.addData("Filtered Velocity", currentVelocity);

        telemetry.addData("Error", error);
        telemetry.addData("Acceleration", acceleration);
        telemetry.addData("Derivative", derivativeError);

        telemetry.addData("Power", power);
        telemetry.addData("Battery Voltage", batteryVoltage);
        telemetry.addData("Loop DT (ms)", dt * 1000);

        telemetry.addLine("=== PIDF ===");

        telemetry.addData("kP", kp);
        telemetry.addData("kI", ki);
        telemetry.addData("kD", kd);
        telemetry.addData("kF", kf);

        telemetry.addData("Integral", integralError);

        telemetry.addLine("=== RLS Model ===");

        telemetry.addData("Alpha", modelAlpha);
        telemetry.addData("Beta", modelBeta);

        telemetry.addData("Residual", modelResidual);

        telemetry.addData(
                "Samples",
                estimator.getSampleCount()
        );

        telemetry.addData(
                "Rejected Samples",
                estimator.getRejectedSamples()
        );

        telemetry.addData(
                "Residual RMS",
                estimator.getResidualRms()
        );

        telemetry.addData(
                "Model Reliable",
                modelReliable
        );

        telemetry.addLine("=== Adaptive Tuning ===");

        telemetry.addData("Auto Tune", autoTuneEnabled);

        telemetry.addData("Candidate kP", candidateKp);
        telemetry.addData("Candidate kF", candidateKf);

        telemetry.update();
    }

    // =====================================================
    // BATTERY VOLTAGE
    // =====================================================

    private double getBatteryVoltage() {

        double voltage = 0;

        for (com.qualcomm.robotcore.hardware.VoltageSensor sensor
                : hardwareMap.voltageSensor) {

            double reading = sensor.getVoltage();

            if (reading > 1) {
                voltage = reading;
                break;
            }
        }

        return voltage > 1 ? voltage : 12.0;
    }

    // =====================================================
    // UTILITY
    // =====================================================

    private static double clamp(
            double value,
            double minimum,
            double maximum
    ) {

        return Math.max(
                minimum,
                Math.min(maximum, value)
        );
    }

    // =====================================================
    // STOP
    // =====================================================

    @Override
    public void stop() {

        upper.setPower(0);
        lower.setPower(0);

        CommandScheduler.getInstance().reset();
    }

    // =====================================================
    // RECURSIVE LEAST SQUARES ESTIMATOR
    // =====================================================

    private static class FlywheelEstimator {

        /*
         * Physical model:
         *
         * acceleration = alpha * velocity + beta * voltage
         *
         * Normalized regression:
         *
         * y = theta[0] * x[0] + theta[1] * x[1]
         *
         * y      = acceleration / 10000
         * x[0]   = velocity / 1000
         * x[1]   = voltage / 12
         *
         * Therefore:
         *
         * alpha = theta[0] * 10
         * beta  = theta[1] / 0.0012
         */

        private final double[] theta = {
                -0.05,
                1.2
        };

        private final double[][] P = {
                {100.0, 0},
                {0, 100.0}
        };

        private int samples = 0;
        private int rejectedSamples = 0;

        private double residual = 0;
        private double residualSquaredAverage = 0;

        private double minVelocity =
                Double.POSITIVE_INFINITY;

        private double maxVelocity =
                Double.NEGATIVE_INFINITY;

        private double minInput =
                Double.POSITIVE_INFINITY;

        private double maxInput =
                Double.NEGATIVE_INFINITY;

        // -------------------------------------------------
        // RLS UPDATE
        // -------------------------------------------------

        public void update(
                double previousVelocity,
                double currentVelocity,
                double averageVoltage,
                double dt
        ) {

            if (dt <= 0
                    || !Double.isFinite(previousVelocity)
                    || !Double.isFinite(currentVelocity)
                    || !Double.isFinite(averageVoltage)) {

                return;
            }

            // Estimate average acceleration.

            double measuredAcceleration =
                    (currentVelocity - previousVelocity) / dt;

            // Approximate average velocity over the interval.

            double averageVelocity =
                    0.5 * (previousVelocity + currentVelocity);

            // Normalize regressors.

            double[] phi = {
                    averageVelocity / 1000.0,
                    averageVoltage / 12.0
            };

            double normalizedOutput =
                    measuredAcceleration / 10000.0;

            // Model prediction.

            double prediction =
                    theta[0] * phi[0]
                            + theta[1] * phi[1];

            residual =
                    normalizedOutput - prediction;

            // Reject extreme disturbances after initial
            // model acquisition.

            if (samples > 30
                    && Math.abs(residual) > 0.75) {

                rejectedSamples++;
                return;
            }

            // RLS forgetting factor.

            double lambda = clamp(
                    forgettingFactor,
                    0.95,
                    1.0
            );

            // P * phi.

            double[] Pphi = new double[2];

            for (int i = 0; i < 2; i++) {

                for (int j = 0; j < 2; j++) {

                    Pphi[i] += P[i][j] * phi[j];
                }
            }

            // lambda + phi' * P * phi.

            double denominator = lambda;

            for (int i = 0; i < 2; i++) {

                denominator += phi[i] * Pphi[i];
            }

            if (!Double.isFinite(denominator)
                    || denominator <= 1e-12) {

                rejectedSamples++;
                return;
            }

            // Kalman gain.

            double[] K = {
                    Pphi[0] / denominator,
                    Pphi[1] / denominator
            };

            // Update parameters.

            for (int i = 0; i < 2; i++) {

                theta[i] += K[i] * residual;
            }

            // Update covariance.

            double[][] newP = new double[2][2];

            for (int i = 0; i < 2; i++) {

                for (int j = 0; j < 2; j++) {

                    double value = P[i][j];

                    for (int k = 0; k < 2; k++) {

                        value -= K[i] * phi[k] * P[k][j];
                    }

                    newP[i][j] = value / lambda;
                }
            }

            // Symmetrize covariance.

            for (int i = 0; i < 2; i++) {

                for (int j = 0; j < 2; j++) {

                    P[i][j] = 0.5 * (
                            newP[i][j] + newP[j][i]
                    );
                }
            }

            // Track residual RMS.

            residualSquaredAverage =
                    0.95 * residualSquaredAverage
                            + 0.05 * residual * residual;

            // Track excitation.

            minVelocity = Math.min(
                    minVelocity,
                    averageVelocity
            );

            maxVelocity = Math.max(
                    maxVelocity,
                    averageVelocity
            );

            minInput = Math.min(
                    minInput,
                    averageVoltage
            );

            maxInput = Math.max(
                    maxInput,
                    averageVoltage
            );

            samples++;
        }

        // -------------------------------------------------
        // MODEL PARAMETERS
        // -------------------------------------------------

        public double getAlpha() {
            return theta[0] * 10.0;
        }

        public double getBeta() {
            return theta[1] / 0.0012;
        }

        public double getResidual() {
            return residual * 10000.0;
        }

        public double getResidualRms() {
            return Math.sqrt(residualSquaredAverage) * 10000.0;
        }

        public int getSampleCount() {
            return samples;
        }

        public int getRejectedSamples() {
            return rejectedSamples;
        }

        // -------------------------------------------------
        // MODEL RELIABILITY
        // -------------------------------------------------

        public boolean isReliable(int minimumSamples) {

            double alpha = getAlpha();
            double beta = getBeta();

            return samples >= minimumSamples

                    && alpha < -0.0001

                    && beta > 0.01

                    && maxVelocity - minVelocity > 500

                    && maxInput - minInput > 0.5

                    && getResidualRms() < 10000

                    && Double.isFinite(alpha)

                    && Double.isFinite(beta);
        }
    }
}
