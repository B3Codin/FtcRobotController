package org.firstinspires.ftc.teamcode;

/** Regression checks for lingering ball readings after shooting and manual lowering. */
public final class JackbotsV3IntakeControlTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static JackbotsTeleOpv3.IntakeControl loadedIntake(boolean yHeldAtStart) {
        JackbotsTeleOpv3.IntakeControl intake = new JackbotsTeleOpv3.IntakeControl(yHeldAtStart);
        intake.update(true, 0, yHeldAtStart, false);
        intake.update(true, 0.4, yHeldAtStart, false);
        expect(intake.intakeUp && intake.colorConfirmed, "A confirmed ball raises the intake");
        return intake;
    }

    private static void confirmationTiming() {
        JackbotsTeleOpv3.ColorConfirmation confirmation = new JackbotsTeleOpv3.ColorConfirmation();
        expect(!confirmation.update(true, 0), "First detection starts the timer");
        expect(!confirmation.update(true, 0.25), "Old 0.25-second threshold no longer confirms");
        expect(!confirmation.update(true, 0.349), "Detection must last the full 0.35 seconds");
        expect(confirmation.update(true, 0.35), "0.35 seconds of uninterrupted color confirms");
        expect(!confirmation.update(false, 0.4), "A clear reading clears confirmation");
        expect(!confirmation.update(true, 0.5), "Next detection starts fresh");
        expect(!confirmation.update(true, 0.849), "Intervals cannot accumulate across clear readings");
        expect(confirmation.update(true, 0.851), "A fresh full interval confirms again");

        JackbotsTeleOpv3.IntakeControl intake = new JackbotsTeleOpv3.IntakeControl(false);
        intake.update(true, 0, false, false);
        intake.update(true, 0.349, false, false);
        expect(!intake.intakeUp && !intake.colorConfirmed, "Intake and indicators wait for the new threshold");
        intake.update(true, 0.35, false, false);
        expect(intake.intakeUp && intake.colorConfirmed, "Intake and indicators use the same confirmation");
    }

    private static void shootingRelease() {
        JackbotsTeleOpv3.IntakeControl intake = loadedIntake(false);
        intake.update(true, 0.5, true, false);
        intake.update(true, 1, true, false);
        expect(intake.intakeUp, "Holding Y keeps the loaded intake up");
        intake.update(true, 1.1, false, true);
        expect(!intake.intakeUp && !intake.colorConfirmed,
                "Y release lowers and clears confirmation even when B and color are held");
        for (int i = 1; i <= 40; i++) {
            intake.update(true, 1.1 + i * 0.05, false, i < 10);
            expect(!intake.intakeUp, "Lingering color cannot reverse the down command");
        }

        // A one-frame dropout must not make the lingering ball look like a new ball.
        intake.update(false, 3.2, false, false);
        intake.update(true, 3.25, false, false);
        intake.update(true, 3.7, false, false);
        expect(!intake.intakeUp, "Short sensor dropout cannot re-arm automatic raising");

        intake.update(false, 4, false, false);
        intake.update(false, 4.101, false, false);
        expect(!intake.intakeUp && !intake.colorConfirmed, "Clearing sensor leaves intake down");
        intake.update(true, 4.2, false, false);
        intake.update(true, 4.549, false, false);
        expect(!intake.intakeUp, "New ball still needs a full detection interval");
        intake.update(true, 4.551, false, false);
        expect(intake.intakeUp && intake.colorConfirmed, "New ball raises intake after the sensor has cleared");

        // Every shot must establish a new down/re-arm cycle, including consecutive shots.
        intake.update(true, 5, true, false);
        intake.update(true, 5.1, false, false);
        intake.update(true, 5.6, false, false);
        intake.update(true, 6, false, false);
        expect(!intake.intakeUp, "Second shot also holds down against a lingering reading");
    }

    private static void manualOverride() {
        JackbotsTeleOpv3.IntakeControl intake = loadedIntake(false);
        intake.update(true, 0.5, false, true);
        expect(!intake.intakeUp, "B lowers even when color is confirmed");
        intake.update(true, 0.6, false, true);
        intake.update(true, 1.1, false, true);
        expect(!intake.intakeUp, "Holding B and a lingering ball cannot raise the intake again");
        intake.update(true, 1.2, false, false);
        intake.update(true, 1.3, false, true);
        expect(intake.intakeUp, "A fresh B press can manually raise while sensor re-arm is blocked");
        intake.update(true, 1.4, false, false);
        intake.update(true, 1.5, false, true);
        expect(!intake.intakeUp, "Next B press lowers again");
        intake.update(false, 1.6, false, false);
        intake.update(false, 1.701, false, false);
        intake.update(true, 1.8, false, false);
        intake.update(true, 2.151, false, false);
        expect(intake.intakeUp, "Manual lowering also re-arms for a new ball after clear");
    }

    private static void startupAndClearRelease() {
        JackbotsTeleOpv3.IntakeControl intake = loadedIntake(true);
        intake.update(true, 0.5, false, false);
        intake.update(true, 0.6, false, false);
        intake.update(true, 1.1, false, false);
        expect(!intake.intakeUp, "Y held at START still gets a persistent lower on release");

        intake = loadedIntake(false);
        intake.update(false, 0.5, true, false);
        expect(intake.intakeUp, "A clear sensor while shooting does not lower early");
        intake.update(false, 0.6, false, false);
        expect(!intake.intakeUp, "Release lowers even when the ball has already cleared");
        intake.update(false, 0.701, false, false);
        intake.update(true, 0.8, false, false);
        intake.update(true, 1.151, false, false);
        expect(intake.intakeUp, "An already-clear sensor can re-arm normally after release");

        intake = new JackbotsTeleOpv3.IntakeControl(false);
        intake.update(false, 0, false, true);
        expect(intake.intakeUp, "B can raise without a ball");
        intake.update(false, 0.1, false, true);
        expect(intake.intakeUp, "Held B toggles only once");
        intake.update(false, 0.2, true, false);
        intake.update(false, 0.3, false, true);
        expect(!intake.intakeUp, "Shoot release takes priority over simultaneous B");
    }

    public static void main(String[] args) {
        if (args.length == 0 || args[0].equals("timing")) confirmationTiming();
        if (args.length == 0 || args[0].equals("shooting")) shootingRelease();
        if (args.length == 0 || args[0].equals("manual")) manualOverride();
        if (args.length == 0 || args[0].equals("startup")) startupAndClearRelease();
        System.out.println("Passed " + checks + " v3 intake control checks.");
    }
}
