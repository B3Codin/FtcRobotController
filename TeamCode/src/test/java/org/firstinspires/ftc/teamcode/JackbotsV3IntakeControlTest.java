package org.firstinspires.ftc.teamcode;

/** Sensor-driven intake control, confirmation timing, and manual override checks. */
public final class JackbotsV3IntakeControlTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static JackbotsTeleOpv3.IntakeControl loadedIntake() {
        JackbotsTeleOpv3.IntakeControl intake = new JackbotsTeleOpv3.IntakeControl();
        intake.update(true, 0, false);
        intake.update(true, 0.5, false);
        expect(intake.intakeUp && intake.colorConfirmed, "Half a second of color raises the intake");
        return intake;
    }

    private static void confirmationTiming() {
        JackbotsTeleOpv3.ColorConfirmation confirmation = new JackbotsTeleOpv3.ColorConfirmation();
        expect(!confirmation.update(true, 0), "First detection starts the timer");
        expect(!confirmation.update(true, 0.35), "Old threshold no longer confirms");
        expect(!confirmation.update(true, 0.499), "Detection must last the full half second");
        expect(confirmation.update(true, 0.5), "Exactly half a second confirms");
        expect(!confirmation.update(false, 0.6), "A clear reading clears confirmation");
        expect(!confirmation.update(true, 1), "Next detection starts fresh");
        expect(!confirmation.update(true, 1.499), "Intervals cannot accumulate across clear readings");
        expect(confirmation.update(true, 1.5), "A fresh full interval confirms again");

        JackbotsTeleOpv3.IntakeControl intake = new JackbotsTeleOpv3.IntakeControl();
        intake.update(true, 0, false);
        intake.update(true, 0.499, false);
        expect(!intake.intakeUp && !intake.colorConfirmed, "Intake and indicators wait for confirmation");
        intake.update(false, 0.4995, false);
        intake.update(true, 1, false);
        intake.update(true, 1.499, false);
        expect(!intake.intakeUp, "Interrupted detection restarts the intake timer too");
        intake.update(true, 1.5, false);
        expect(intake.intakeUp && intake.colorConfirmed, "Intake and indicators confirm together");
    }

    private static void colorLossLowers() {
        JackbotsTeleOpv3.IntakeControl intake = loadedIntake();
        intake.update(true, 1, false);
        expect(intake.intakeUp, "Intake stays up while color remains");
        intake.update(false, 1.01, false);
        expect(!intake.intakeUp && !intake.colorConfirmed, "First clear reading lowers and clears green without shooting");
        intake.update(false, 1.02, false);
        expect(!intake.intakeUp, "Continued clear readings keep the intake down");

        intake.update(true, 2, false);
        intake.update(true, 2.499, false);
        expect(!intake.intakeUp, "Next ball cannot raise early");
        intake.update(true, 2.5, false);
        expect(intake.intakeUp, "Next ball raises after half a second");
        intake.update(false, 2.51, false);
        intake.update(true, 2.52, false);
        intake.update(true, 3.019, false);
        expect(!intake.intakeUp, "Even a brief color loss lowers and restarts confirmation");
        intake.update(true, 3.021, false);
        expect(intake.intakeUp, "A brief color loss cannot permanently block the next lift");
    }

    private static void manualOverride() {
        JackbotsTeleOpv3.IntakeControl intake = loadedIntake();
        intake.update(true, 0.6, true);
        expect(!intake.intakeUp, "B lowers even with confirmed color");
        intake.update(true, 1, true);
        intake.update(true, 2, true);
        expect(!intake.intakeUp, "Held B and the same ball cannot undo manual lowering");
        intake.update(true, 2.1, false);
        intake.update(true, 2.2, true);
        expect(intake.intakeUp, "A new B press can manually raise");
        intake.update(false, 2.3, true);
        expect(!intake.intakeUp, "Color loss lowers a manual raise even if B remains held");
        intake.update(true, 3, false);
        intake.update(true, 3.5, false);
        expect(intake.intakeUp, "Color loss re-arms detection after manual override");

        intake = new JackbotsTeleOpv3.IntakeControl();
        intake.update(false, 0, false);
        expect(!intake.intakeUp, "Starts down on an empty sensor");
        intake.update(false, 0.1, true);
        intake.update(false, 0.2, true);
        intake.update(false, 0.3, false);
        expect(intake.intakeUp, "B can park intake up while the sensor remains empty");
        intake.update(true, 0.4, false);
        intake.update(false, 0.45, false);
        expect(!intake.intakeUp, "Losing even an unconfirmed color lowers a manually raised intake");

        intake.update(true, 1, false);
        intake.update(false, 1.1, true);
        expect(intake.intakeUp, "Fresh B input takes priority over simultaneous color loss");
        intake.update(false, 1.2, true);
        expect(intake.intakeUp, "Holding B cannot toggle repeatedly");
    }

    public static void main(String[] args) {
        confirmationTiming();
        colorLossLowers();
        manualOverride();
        System.out.println("Passed " + checks + " v3 intake control checks.");
    }
}
