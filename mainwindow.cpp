#include "mainwindow.h"
#include "ui_mainwindow.h"

#include "blescanner.h"
#include "blelink.h"
#include "scanpage.h"


namespace {

// The app's settle detector is a UI hint. MV arrives at 4 Hz, so two
// consecutive in-tolerance samples is ~500 ms - coarser than the firmware's
// own 50 Hz check by design. The firmware still decides whether FIRE runs.
constexpr double kTolAbs      = 0.3;    // volts
constexpr double kTolFrac     = 0.02;   // 2 % of setpoint
constexpr int    kInTolNeeded = 2;

// MV doubles as the liveness indicator (design notes S6). If it stops, the
// link is sick even without a disconnect - never leave Activate live on
// stale telemetry.
constexpr int    kMvStaleMs   = 1500;

// Worst-case train is 7 x 70 ms + 6 x 200 ms = 1690 ms. If no DONE arrives
// well past that, a message was dropped; recover rather than stick in Firing.
constexpr int    kFireTimeoutMs = 4000;

// FIRE -> ACK FIRE. One BLE round trip plus whatever MV lines are queued
// ahead of it on the device (paced at 25 ms). Without this, a lost FIRE or a
// firmware that never answers left "fire requested..." on screen for good.
constexpr int    kFireAckTimeoutMs = 2000;

constexpr int    kOutcomeHoldMs = 2500;

constexpr int    kLogMaxRows       = 200;    // listLog is a session log, not a history

// Voltage range, mirroring the firmware's V_MIN / V_MAX. The picture tracks
// the acknowledged setpoint across this range in four even bands.
constexpr double kVMin = 2.0;
constexpr double kVMax = 45.0;

// How long the electrocuted picture and firing theme stay up after a train
// starts. The longest train is 7 x 70 + 6 x 200 = 1690 ms, so this always
// outlasts it; the theme is also held for as long as the state is Firing.
constexpr int    kZapMs = 3000;

const char *pictureForVolts(double v)
{
    // happy -> normal -> asustado -> freaking, low to high.
    static const char *const kBands[] = {
        ":/happy.png", ":/normal.png", ":/asustado.png", ":/freaking.png" };
    const double width = (kVMax - kVMin) / 4.0;          // 10.75 V per band
    const int band = qBound(0, int((v - kVMin) / width), 3);
    return kBands[band];
}

// Firing theme: appended to the .ui's Instrument Light sheet for kZapMs from
// every train start, app or button. Later rules of equal specificity win,
// which is why the id-qualified :disabled rules are repeated - otherwise the
// base sheet's #activate:disabled would outrank the generic one here.
// lblState keeps its own per-state colour; its widget sheet outranks this.
const char *const kFiringSheet = R"(
/* ---- firing theme ---- */
QMainWindow, QStackedWidget, QWidget#centralwidget { background-color: #1f0a05; }
QLabel            { color: #ffe3cc; }
QLabel#lblStatus  { color: #f5a36b; }
QPushButton       { color: #ffe3cc; background-color: #3a150a; border-color: #7a2e12; }
QPushButton:disabled,
QPushButton#activate:disabled,
QPushButton#abort:disabled { color: #8a5a45; background-color: #2a0f07; border-color: #4a1d0e; }
QListWidget       { color: #ffe3cc; background-color: #2a0f07; border-color: #7a2e12; }
QLCDNumber        { border: 2px solid #ff6a00; }
)";
constexpr qint64 kBackExitWindowMs = 2000;   // second Back within this exits

// Instrument Light state colours. Kept next to the state machine rather than
// in the stylesheet because lblState's colour is a function of m_state, and
// Qt stylesheets cannot express that.
constexpr auto kColOffline  = "#5c6f7e";   // muted - nothing to act on
constexpr auto kColSettling = "#b45309";   // amber - not ready yet
constexpr auto kColArmed    = "#1c8a4d";   // green - Activate is live
constexpr auto kColFiring   = "#d97706";   // orange - delivering
constexpr auto kColFault    = "#c0392b";   // red - reserved for faults

} // namespace

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , m_scanner(new BleScanner(this))
{
    ui->setupUi(this);

    // The stylesheet colours the readouts, but only Flat and Filled segments
    // honour the foreground colour at all - the default Outline style draws
    // from the palette's light/dark roles and disappears on a pale window.
    for (QLCDNumber *lcd : { ui->lcdpulses, ui->lcdduration, ui->lcdspacing,
                             ui->lcdsetvolt, ui->readvolt })
        lcd->setSegmentStyle(QLCDNumber::Flat);

    // Fault and outcome messages run longer than one line at 22 pt on a
    // phone. Without wrapping, the label widens the whole layout instead.
    ui->lblState->setWordWrap(true);

    // Wrap the existing form as page 0. takeCentralWidget() detaches it
    // without destroying it, so every ui-> pointer stays valid.
    m_mainPage = takeCentralWidget();
    m_scanPage = new ScanPage;

    m_stack = new QStackedWidget(this);
    m_stack->addWidget(m_mainPage);
    m_stack->addWidget(m_scanPage);
    setCentralWidget(m_stack);
    m_stack->setCurrentWidget(m_mainPage);

    m_scanner->setNamePrefix(QStringLiteral("EPORATOR"));
    m_link = new BleLink(this);

    connect(m_scanner, &BleScanner::deviceFound, this, &MainWindow::onDeviceFound);
    connect(m_scanner, &BleScanner::status,      this, &MainWindow::onStatus);
    connect(m_scanner, &BleScanner::finished,    this, &MainWindow::onScanFinished);

    connect(m_link, &BleLink::status,       this, &MainWindow::onStatus);
    connect(m_link, &BleLink::lineReceived, this, &MainWindow::onLineReceived);
    connect(m_link, &BleLink::ready,        this, &MainWindow::onLinkReady);
    connect(m_link, &BleLink::disconnected, this, &MainWindow::onLinkDisconnected);

    connect(m_scanPage, &ScanPage::deviceChosen,    this, &MainWindow::onDeviceChosen);
    connect(m_scanPage, &ScanPage::rescanRequested, this, &MainWindow::startScan);
    connect(m_scanPage, &ScanPage::cancelled,       this, &MainWindow::showMainPage);

    // Explicit, not connectSlotsByName. The auto-connection wants
    // on_activate_clicked(); naming it anything else silently wires nothing,
    // which is exactly how this button spent its first life doing nothing.
    connect(ui->activate, &QPushButton::clicked, this, &MainWindow::onActivateClicked);
    connect(ui->abort,    &QPushButton::clicked, this, &MainWindow::onAbortClicked);

    m_mvWatchdog = new QTimer(this);
    m_mvWatchdog->setSingleShot(true);
    connect(m_mvWatchdog, &QTimer::timeout, this, &MainWindow::onMvStale);

    m_fireWatchdog = new QTimer(this);
    m_fireWatchdog->setSingleShot(true);
    connect(m_fireWatchdog, &QTimer::timeout, this, &MainWindow::onFireTimeout);

    m_outcomeTimer = new QTimer(this);
    m_outcomeTimer->setSingleShot(true);
    connect(m_outcomeTimer, &QTimer::timeout, this, [this] {
        m_outcomeHeld = false;
        updateStateLabel();
    });

    // Captured once; applyFiringTheme() appends to it and restores it.
    m_baseSheet = styleSheet();

    m_zapTimer = new QTimer(this);
    m_zapTimer->setSingleShot(true);
    connect(m_zapTimer, &QTimer::timeout, this, [this] {
        m_zap = false;
        applyFiringTheme(m_state == State::Firing);
        updatePicture();
    });

    setControlsEnabled(false);
    m_state = State::Settling;          // force setState() to actually apply
    setState(State::Offline);
}

MainWindow::~MainWindow() { delete ui; }

void MainWindow::startScan()
{
    m_scanPage->reset();
    m_stack->setCurrentWidget(m_scanPage);
    m_scanner->start();
}

void MainWindow::showMainPage()
{
    m_scanner->stop();
    m_stack->setCurrentWidget(m_mainPage);
}

void MainWindow::on_btnConnect_clicked()
{
    qDebug() << "[ui] btnConnect clicked, ready=" << m_link->isReady();

    if (m_link->isReady()) {
        m_link->disconnectFromDevice();
        return;
    }
    startScan();
}

void MainWindow::onDeviceFound(const QString &name, const QString &addr, int rssi)
{
    m_scanPage->addDevice(QStringLiteral("%1\n%2   %3 dBm")
                              .arg(name, addr).arg(rssi));
}

void MainWindow::onScanFinished()
{
    m_scanPage->setBusy(false);
    const int n = m_scanPage->deviceCount();
    m_scanPage->setTitle(n == 0 ? tr("No electroporators found")
                                : tr("%1 found - tap to connect").arg(n));
}

void MainWindow::onDeviceChosen(int row)
{
    const auto &devices = m_scanner->results();
    if (row < 0 || row >= devices.size()) return;

    m_scanner->stop();
    m_scanPage->setBusy(true);
    m_scanPage->setTitle(tr("Connecting..."));
    m_link->connectTo(devices.at(row));

    QTimer::singleShot(12000, this, [this] {
        if (!m_link->isReady() && m_stack->currentWidget() == m_scanPage) {
            m_scanPage->setTitle(tr("Connection failed - rescan"));
            m_scanPage->setBusy(false);
        }
    });
}

// Parameter buttons only. Activate and Abort are governed by setState(),
// since being connected is not sufficient to fire.
void MainWindow::setControlsEnabled(bool up)
{
    ui->npulses->setEnabled(up);
    ui->pulseduration->setEnabled(up);
    ui->pulsespacing->setEnabled(up);
    ui->setvolt->setEnabled(up);
}

void MainWindow::onLinkReady()
{
    showMainPage();
    setControlsEnabled(true);
    ui->btnConnect->setText(tr("Disconnect"));

    m_inTolCount = 0;
    m_mvStale    = true;
    setState(State::Settling);

    // ready() now means the CCCD write completed, so this delay is only
    // belt-and-braces against Android's ordering quirks.
    QTimer::singleShot(100, this, [this]{ if (m_link->isReady()) m_link->send("GET ALL"); });
}

void MainWindow::onLinkDisconnected()
{
    setControlsEnabled(false);
    ui->btnConnect->setText(tr("Connect"));

    m_mvWatchdog->stop();
    m_fireWatchdog->stop();
    m_inTolCount = 0;
    m_mvStale    = true;
    m_faultReason.clear();      // GET ALL re-reports a latched fault on reconnect
    m_firePending = false;
    m_simulated   = false;
    m_zap         = false;      // setState(Offline) below restores theme + picture
    m_zapTimer->stop();
    setState(State::Offline);
}

void MainWindow::onStatus(const QString &msg)
{
    ui->lblStatus->setText(msg);
    qDebug() << "[status]" << msg;
}

// ---------------------------------------------------------------- state

void MainWindow::setState(State s)
{
    if (m_state == s) return;
    m_state = s;

    // Every train start - app FIRE, device button, or a PULSE for a train
    // whose ACK was lost - comes through here, so this is the one place the
    // electrocuted picture and firing theme are triggered.
    if (s == State::Firing) {
        m_zap = true;
        m_zapTimer->start(kZapMs);
    }
    applyFiringTheme(m_zap || s == State::Firing);
    updatePicture();

    // Not while a FIRE is unanswered: MV can bounce Armed -> Settling -> Armed
    // before the ACK arrives, and that must not hand back a second tap.
    ui->activate->setEnabled(s == State::Armed && !m_firePending);
    ui->abort->setEnabled(s == State::Firing);

    // A fault, a new train or a lost link outranks any held result message. Without this,
    // FAULT arriving inside the hold window changes the picture but leaves
    // the previous "done - N pulses" text on screen.
    if (s == State::Fault || s == State::Firing || s == State::Offline) {
        m_outcomeHeld = false;
        m_outcomeTimer->stop();
    }

    updateStateLabel();
}

void MainWindow::updateStateLabel()
{
    if (m_outcomeHeld) return;          // let the last result stay readable

    QString text;
    QString colour;
    switch (m_state) {
    case State::Offline:
        text   = tr("not connected");
        colour = kColOffline;
        break;
    case State::Settling:
        text = m_mvStale ? tr("waiting for telemetry")
                         : tr("settling   %1 / %2 V")
                               .arg(m_mv, 0, 'f', 1).arg(m_p.volts, 0, 'f', 1);
        colour = kColSettling;
        break;
    case State::Armed:
        text   = m_simulated ? tr("armed at %1 V (SIMULATED)").arg(m_p.volts, 0, 'f', 1)
                             : tr("armed at %1 V").arg(m_p.volts, 0, 'f', 1);
        colour = kColArmed;
        break;
    case State::Firing:
        text   = tr("firing...");
        colour = kColFiring;
        break;
    case State::Fault:
        text   = faultText();
        colour = kColFault;
        break;
    }
    ui->lblState->setText(text);
    setStateColour(colour);
}

// setStyleSheet re-polishes the widget, and updateStateLabel() runs on every
// MV sample - 4 Hz - while settling. Only touch the sheet on a real change.
void MainWindow::setStateColour(const QString &colour)
{
    if (colour.isEmpty() || colour == m_stateColour) return;
    m_stateColour = colour;
    ui->lblState->setStyleSheet(QStringLiteral("color: %1;").arg(colour));
}

void MainWindow::showOutcome(const QString &msg, const QString &colour)
{
    ui->lblState->setText(msg);
    setStateColour(colour);          // empty keeps whatever the state set
    m_outcomeHeld = true;
    m_outcomeTimer->start(kOutcomeHoldMs);
}

// The three regulator faults mean different things at the bench, and all of
// them are cleared the same way: the firmware restarts the loop on SET PV.
QString MainWindow::faultText() const
{
    if (m_faultReason == QLatin1String("VOLT TRIP"))
        return tr("overvoltage trip - output parked. Set voltage to clear");
    if (m_faultReason == QLatin1String("VOLT RAIL"))
        return tr("voltage unreachable on this supply. Set a lower voltage");
    if (m_faultReason == QLatin1String("VOLT NOCONV"))
        return tr("voltage won't settle - check sense divider. Set voltage to retry");
    if (!m_faultReason.isEmpty())
        return tr("fault: %1").arg(m_faultReason);
    return tr("regulator fault - check the supply and sense divider");
}

void MainWindow::logLine(const QString &line)
{
    ui->listLog->addItem(line);
    while (ui->listLog->count() > kLogMaxRows)
        delete ui->listLog->takeItem(0);
    ui->listLog->scrollToBottom();
}

// Every way out of a fire request - DONE, NAK FIRE, a watchdog - lands here.
// A FAULT that arrived meanwhile outranks it: on an overvoltage trip the
// firmware sends FAULT VOLT TRIP and then DONE ABORT, and dropping back to
// Settling on the DONE would hide the fault and let the app re-arm.
// One place decides the picture. Precedence: a train in progress (or just
// started), then a fault, then the voltage band of the acknowledged setpoint.
// The setpoint rather than MV: it is what the next train will deliver, and it
// does not flicker across a band edge on ADC noise.
void MainWindow::updatePicture()
{
    QString key;
    if (m_zap || m_state == State::Firing) key = QStringLiteral(":/electrocuted.png");
    else if (m_state == State::Fault)      key = QStringLiteral(":/freaking.png");
    else                                   key = QLatin1String(pictureForVolts(m_p.volts));

    if (key == m_pixKey) return;        // PNG decode is not free; MV arrives at 4 Hz
    m_pixKey = key;
    ui->pollo->setPixmap(QPixmap(key));
}

// Re-polishes the whole window, so only on a real change.
void MainWindow::applyFiringTheme(bool on)
{
    if (on == m_themeOn) return;
    m_themeOn = on;
    setStyleSheet(on ? m_baseSheet + QLatin1String(kFiringSheet) : m_baseSheet);
}

// NAK FIRE <why> [BTN]. A refusal of the device button must not disturb a
// FIRE the app itself has in flight, so it only reports.
void MainWindow::fireRefused(const QString &why, bool fromButton)
{
    if (why == "BUSY") {
        if (fromButton) return;         // button pressed mid-train; train carries on
        // A train IS running - we missed its start. Treat it as one, so Abort
        // is live and the DONE watchdog covers it.
        m_firePending = false;
        if (m_state != State::Fault) setState(State::Firing);
        m_fireWatchdog->start(kFireTimeoutMs);
        return;
    }
    if (why == "FAULT") {
        // The device has a latched fault the app never heard about - its FAULT
        // line was dropped. Go to Fault and ask for the reason.
        if (!fromButton) endTrain();
        setState(State::Fault);
        m_link->send(QStringLiteral("GET ALL"));
        return;
    }
    const QString reason =
          why == "VOLT"  ? tr("voltage not settled")
        : why == "PARAM" ? tr("parameters out of range")
        : why == "CAL"   ? tr("device is in calibration mode")
                         : (why.isEmpty() ? tr("?") : why);
    if (!fromButton) endTrain();
    if (m_state != State::Fault)
        showOutcome(fromButton ? tr("button refused: %1").arg(reason)
                               : tr("fire refused: %1").arg(reason),
                    kColFault);
}

void MainWindow::endTrain()
{
    m_firePending = false;
    m_fireWatchdog->stop();
    m_inTolCount = 0;
    if (m_state != State::Fault)
        setState(State::Settling);
}

void MainWindow::refreshArming()
{
    // Firing and Fault are device-declared. A measurement does not clear them;
    // only DONE, a NAK, or a timeout does.
    if (m_state == State::Offline || m_state == State::Firing
        || m_state == State::Fault)
        return;

    const bool armed = !m_mvStale && m_inTolCount >= kInTolNeeded;
    setState(armed ? State::Armed : State::Settling);
}

void MainWindow::onMeasured(double volts)
{
    m_mv      = volts;
    m_mvStale = false;
    // Fixed one decimal on both voltage readouts. display(double) drops the
    // trailing zero, so a setpoint of 30.0 would render "30" beside a
    // measurement of "30.1" and read as two different precisions.
    ui->readvolt->display(QString::number(volts, 'f', 1));
    m_mvWatchdog->start(kMvStaleMs);

    const double tol = qMax(kTolAbs, kTolFrac * m_p.volts);
    if (qAbs(volts - m_p.volts) <= tol) {
        if (m_inTolCount < kInTolNeeded) ++m_inTolCount;
    } else {
        m_inTolCount = 0;
    }

    refreshArming();
    if (m_state == State::Settling) updateStateLabel();
}

void MainWindow::onMvStale()
{
    m_mvStale    = true;
    m_inTolCount = 0;
    refreshArming();
    updateStateLabel();
}

void MainWindow::onFireTimeout()
{
    // Firing means ACK FIRE arrived, so the train started and only its result
    // is missing. Anything else means the request itself went unanswered.
    logLine(m_state == State::Firing
                ? tr("(no DONE - train result unknown)")
                : tr("(no ACK FIRE - request not confirmed)"));
    endTrain();
    showOutcome(tr("no reply from device"), kColFault);
}

// ------------------------------------------------------------- rx parsing

void MainWindow::onLineReceived(const QString &line)
{
    const QStringList t = line.trimmed().split(' ', Qt::SkipEmptyParts);
    if (t.isEmpty()) return;

    if (t[0] == "MV" && t.size() >= 2) {
        onMeasured(t[1].toDouble());          // streamed, not logged
        return;
    }

    qDebug() << "[RX]" << line;

    // "ACK FIRE" is two tokens; the parameter ACKs are three. Check it first.
    if (t[0] == "ACK" && t.value(1) == "FIRE") {
        if (t.value(2) == "BTN")
            ui->lblStatus->setText(tr("Fired from the device button"));
        m_firePending = false;
        setState(State::Firing);
        m_fireWatchdog->start(kFireTimeoutMs);   // now waiting for DONE
        logLine(line);
        return;
    }

    if (t[0] == "ACK" && t.size() >= 3) {
        const double v = t[2].toDouble();
        if      (t[1] == "NP") { m_p.nPulses = int(v); ui->lcdpulses->display(int(v)); }
        else if (t[1] == "PW") { m_p.widthMs = int(v); ui->lcdduration->display(int(v)); }
        else if (t[1] == "PG") { m_p.gapMs   = int(v); ui->lcdspacing->display(int(v)); }
        else if (t[1] == "PV") {
            m_p.volts = v;
            ui->lcdsetvolt->display(QString::number(v, 'f', 1));
            updatePicture();
            // The firmware restarts its loop and clears any latched fault on
            // every accepted SET PV. Mirror that, or refreshArming() - which
            // leaves Fault alone - keeps the app stuck in Fault forever.
            if (m_state == State::Fault) {
                m_faultReason.clear();
                setState(State::Settling);
            }
            // New target means not settled, whatever the last reading said.
            m_inTolCount = 0;
            refreshArming();
            updateStateLabel();
        }
        return;
    }

    // Firmware sends "PULSE 3/5". Accept "PULSE 3 5" as well.
    if (t[0] == "PULSE" && t.size() >= 2) {
        const QStringList pn = t[1].split('/');
        const QString i = pn.value(0);
        const QString n = pn.size() >= 2 ? pn.value(1) : t.value(2, tr("?"));
        m_fireWatchdog->start(kFireTimeoutMs);   // each pulse re-arms it
        // A PULSE proves a train is running even if its ACK FIRE was lost.
        m_firePending = false;
        if (m_state != State::Firing && m_state != State::Fault)
            setState(State::Firing);
        if (!m_outcomeHeld && m_state == State::Firing)
            ui->lblState->setText(tr("pulse %1 of %2").arg(i, n));
        return;
    }

    // "DONE 5", or "DONE ABORT 2/5" - the count is how many pulses were
    // actually delivered before the abort.
    if (t[0] == "DONE") {
        logLine(line);
        const bool aborted = (t.value(1) == "ABORT");
        endTrain();
        if (m_state == State::Fault) return;     // keep the fault on screen

        if (aborted) {
            const QStringList pn = t.value(2).split('/');
            showOutcome(pn.size() == 2
                            ? tr("aborted after %1 of %2 pulses").arg(pn[0], pn[1])
                            : tr("aborted"),
                        kColSettling);
        } else {
            showOutcome(tr("done - %1 pulses").arg(t.value(1)), kColArmed);
        }
        return;
    }

    if (t[0] == "FAULT") {
        logLine(line);
        m_faultReason = t.mid(1).join(' ');
        if (m_state == State::Fault) updateStateLabel();   // reason may differ
        else                         setState(State::Fault);
        return;
    }

    if (t[0] == "NAK") {
        logLine(line);
        const QString what = t.value(1);
        if (what == "FIRE") {
            // "NAK FIRE VOLT" from the app's FIRE, "NAK FIRE VOLT BTN" from
            // the device button.
            fireRefused(t.value(2), t.value(3) == "BTN");
        } else if (what == "ABORT") {
            // Train finished before ABORT arrived; DONE already covers it.
        } else if (what == "BUSY") {
            ui->lblStatus->setText(tr("Parameters are locked while a train runs"));
        } else if (what == "FULL") {
            ui->lblStatus->setText(tr("Device busy - command dropped, try again"));
        } else {
            ui->lblStatus->setText(tr("Device rejected %1").arg(what));
        }
        return;
    }

    // e.g. "WARN SIMULATED PLANT - not for use" from a firmware built with
    // SIMULATE_PLANT=1. Surface it where it will be seen, not just in the log.
    if (t[0] == "WARN") {
        logLine(line);
        ui->lblStatus->setText(t.mid(1).join(' '));
        if (line.contains(QLatin1String("SIMULATED"))) {
            m_simulated = true;         // lblStatus gets overwritten; lblState keeps it
            updateStateLabel();
        }
        return;
    }

    logLine(line);
}

void MainWindow::keyPressEvent(QKeyEvent *e)
{
    if (e->key() != Qt::Key_Back) {
        QMainWindow::keyPressEvent(e);
        return;
    }

    if (m_stack->currentWidget() == m_scanPage) {
        showMainPage();
        e->accept();
        return;
    }

    // The device finishes a train whatever the app does (design notes S7
    // item 6), but leaving now would hide its result. Swallow Back until DONE.
    if (m_state == State::Firing) {
        ui->lblStatus->setText(tr("Train running - wait for it to finish"));
        e->accept();
        return;
    }

    // Connected: one stray Back used to close the app and drop the link.
    // Ask for a second press, the usual Android pattern.
    if (m_link->isReady()) {
        if (!m_backPressed.isValid() || m_backPressed.elapsed() > kBackExitWindowMs) {
            m_backPressed.start();
            ui->lblStatus->setText(tr("Press Back again to disconnect and exit"));
            e->accept();
            return;
        }
        m_link->disconnectFromDevice();
    }

    QMainWindow::keyPressEvent(e);   // ignored -> Android closes the activity
}

// ---------------------------------------------------------------- actions

void MainWindow::onActivateClicked()
{
    if (!m_link->isReady()) { ui->lblStatus->setText(tr("Not connected")); return; }

    // The button is only enabled in Armed, and the firmware re-checks anyway.
    m_link->send(QStringLiteral("FIRE"));

    // No double-tap while the request is in flight. m_firePending holds
    // Activate off until ACK FIRE, NAK FIRE, a PULSE, the watchdog or a
    // disconnect clears it - an MV-driven re-arm cannot bring it back early.
    m_firePending = true;
    ui->activate->setEnabled(false);
    m_fireWatchdog->start(kFireAckTimeoutMs);
    if (!m_outcomeHeld) ui->lblState->setText(tr("fire requested..."));
}

void MainWindow::onAbortClicked()
{
    if (!m_link->isReady()) return;
    m_link->send(QStringLiteral("ABORT"));
}

void MainWindow::askAndSend(const QString &title, const QString &unit,
                            const QString &key, double cur,
                            double lo, double hi, int decimals)
{
    if (!m_link->isReady()) { ui->lblStatus->setText(tr("Not connected")); return; }

    QInputDialog dlg(this);
    dlg.setInputMode(QInputDialog::DoubleInput);
    dlg.setWindowTitle(title);
    dlg.setLabelText(tr("%1 to %2 %3").arg(lo).arg(hi).arg(unit));
    dlg.setDoubleRange(lo, hi);
    dlg.setDoubleDecimals(decimals);
    dlg.setDoubleValue(cur);
    dlg.setDoubleStep(decimals == 0 ? 1.0 : 0.5);

    // Instrument Light again. The dialog is a top-level window, so MainWindow's
    // stylesheet does not reach it - these rules have to be repeated here.
    dlg.setStyleSheet(R"(
        QInputDialog, QDialog {
            background-color: #eef2f5;
        }
        QLabel {
            color: #5c6f7e;
            font-size: 24px;
            padding: 8px;
        }
        QDoubleSpinBox {
            color: #59d3e8;
            background-color: #0e2029;
            selection-background-color: #1264a3;
            selection-color: #ffffff;
            font-size: 40px;
            min-height: 80px;
            padding: 4px 8px;
            border: 1px solid #21323d;
            border-radius: 6px;
        }
        QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {
            width: 70px;
            background-color: #1b3240;
        }
        QPushButton {
            color: #16232e;
            background-color: #ffffff;
            font-size: 22px;
            min-height: 64px;
            min-width: 130px;
            border: 1px solid #c8d2da;
            border-radius: 8px;
        }
        QPushButton:pressed {
            background-color: #dbe6ef;
            border-color: #1264a3;
        }
    )");

    if (dlg.exec() != QDialog::Accepted) return;
    const double v = dlg.doubleValue();

    m_link->send(QStringLiteral("SET %1 %2").arg(key).arg(v, 0, 'f', decimals));
    // LCD deliberately not touched here - it updates on ACK.
}

void MainWindow::on_npulses_clicked()
{ askAndSend(tr("Pulses"), "", "NP", m_p.nPulses, 2, 7, 0); }

void MainWindow::on_pulseduration_clicked()
{ askAndSend(tr("Duration"), "ms", "PW", m_p.widthMs, 10, 70, 0); }

void MainWindow::on_pulsespacing_clicked()
{ askAndSend(tr("Spacing"), "ms", "PG", m_p.gapMs, 25, 200, 0); }

void MainWindow::on_setvolt_clicked()
{ askAndSend(tr("Voltage"), "V", "PV", m_p.volts, kVMin, kVMax, 1); }
