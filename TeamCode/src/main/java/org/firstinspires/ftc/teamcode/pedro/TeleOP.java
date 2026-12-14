package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "TeleOP", group = "TeleOp")
public class TeleOP extends OpMode {
    // pedropathing follower & starting pose
    private Follower follower;
    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));

    // auxiliary motors
    private DcMotorEx rampDrive;
    private DcMotorEx shooterDrive;

    // battery sensor
    private VoltageSensor batteryVoltageSensor;

    // states & toggles
    private boolean fieldCentric = true;
    private boolean slowMode = false;
    private double shooterPower = 0.0;
    private double rampPower = 0.0;

    // edge detection (gamepad1)
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastY = false;
    private boolean lastX = false;

    // constants
    private static final double NORMAL_SPEED = 1.0;
    private static final double SLOW_SPEED = 0.35;
    private static final double SHOOTER_TARGET_POWER = 0.85;
    private static final double RAMP_FEED_POWER = 0.75;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        rampDrive = hardwareMap.get(DcMotorEx.class, "ramp_drive");
        shooterDrive = hardwareMap.get(DcMotorEx.class, "shooter_drive");

        rampDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        rampDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooterDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rampDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        telemetry.setMsTransmissionInterval(50);
        telemetry.addData("Status", "TeleOP - Pronto");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleDrivetrain();
        handleMechanisms();
        follower.update();
        updateTelemetry();
    }

    private void handleDrivetrain() {
        // toggle slow mode (A)
        boolean currentA = gamepad1.a;
        if (currentA && !lastA) {
            slowMode = !slowMode;
        }
        lastA = currentA;

        // toggle field-centric / robot-centric (B)
        boolean currentB = gamepad1.b;
        if (currentB && !lastB) {
            fieldCentric = !fieldCentric;
        }
        lastB = currentB;

        // reset heading to 0 deg (START)
        if (gamepad1.start) {
            Pose currentPose = follower.pose();
            follower.setPose(new Pose(currentPose.x(), currentPose.y(), 0));
        }

        double speedMultiplier = slowMode ? SLOW_SPEED : NORMAL_SPEED;

        double forward = -gamepad1.left_stick_y * speedMultiplier;
        double lateral = -gamepad1.left_stick_x * speedMultiplier;
        double turn = -gamepad1.right_stick_x * speedMultiplier;

        if (fieldCentric) {
            DrivePowers powers = ManualDrive.fieldCentric(
                    forward,
                    lateral,
                    turn,
                    follower.pose().heading()
            );
            follower.manual(powers);
        } else {
            follower.manual(forward, lateral, turn);
        }
    }

    private void handleMechanisms() {
        // shooter toggle 85% (Y)
        boolean currentY = gamepad1.y;
        if (currentY && !lastY) {
            shooterPower = (shooterPower == 0.0) ? SHOOTER_TARGET_POWER : 0.0;
        }
        lastY = currentY;

        // shooter toggle 100% boost (X)
        boolean currentX = gamepad1.x;
        if (currentX && !lastX) {
            shooterPower = (shooterPower == 0.0) ? 1.0 : 0.0;
        }
        lastX = currentX;

        shooterDrive.setPower(shooterPower);

        // ramp feed forward/reverse (RT / LT)
        if (gamepad1.right_trigger > 0.1) {
            rampPower = gamepad1.right_trigger * RAMP_FEED_POWER;
        } else if (gamepad1.left_trigger > 0.1) {
            rampPower = -gamepad1.left_trigger * RAMP_FEED_POWER;
        } else {
            rampPower = 0.0;
        }

        rampDrive.setPower(rampPower);
    }

    private void updateTelemetry() {
        Pose pose = follower.pose();

        telemetry.addLine("=== PEDROPATHING POSE ===");
        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f°", Math.toDegrees(pose.heading()));
        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addLine("\n=== DRIVE & SYSTEM ===");
        telemetry.addData("Drive Mode", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("Speed Mode", slowMode ? "SLOW (35%)" : "NORMAL (100%)");
        telemetry.addData("Battery", "%.2f V", batteryVoltageSensor.getVoltage());

        telemetry.addLine("\n=== MECHANISMS ===");
        telemetry.addData("Shooter", shooterPower > 0 ? String.format("ON (%.0f%%)", shooterPower * 100) : "OFF");
        telemetry.addData("Shooter Vel (ticks/s)", "%.0f", shooterDrive.getVelocity());
        telemetry.addData("Ramp", rampPower != 0 ? String.format("ACTIVE (%.0f%%)", rampPower * 100) : "IDLE");

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("Sticks=Drive | A=Slow | B=Field/Robot | Start=Zero Heading");
        telemetry.addLine("Y=Shooter 85% | X=Shooter 100% | RT/LT=Ramp In/Out");

        telemetry.update();
    }
}