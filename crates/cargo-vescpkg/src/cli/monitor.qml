import QtQuick 2.15
import QtQuick.Layouts 1.15
import Vedder.vesc.vescinterface 1.0

Rectangle {
    id: root
    property string tabTitle: "Monitor"
    anchors.fill: parent
    color: "#101820"

    readonly property var commands: VescIf.commands()
    property bool connected: VescIf.isPortConnected()
    property bool hasSample: false
    property bool fresh: false
    property real voltage: 0
    property real mosfetTemp: 0
    property real motorTemp: 0
    property double queryCount: -1

    readonly property color mint: "#64e3bd"
    readonly property color amber: "#ffc66e"
    readonly property color red: "#ff7777"
    readonly property color muted: "#91a1ae"
    readonly property color ink: "#f2f6f8"
    readonly property color accent: fresh ? mint : (connected ? amber : red)

    function clearReadings() {
        hasSample = false
        fresh = false
        voltage = 0
        mosfetTemp = 0
        motorTemp = 0
        queryCount = -1
        staleTimer.stop()
    }

    function poll() {
        if (!connected || !root.visible)
            return
        // STATUS_COMMAND in src/main.rs. This app-data endpoint is read-only.
        commands.sendCustomAppData(new Uint8Array([1]).buffer)
    }

    function receive(data) {
        if (!connected || !data || data.byteLength !== 11)
            return

        var view = new DataView(data)
        if (view.getUint8(0) !== 1)
            return
        var nextVoltage = view.getUint16(1, false) / 100.0
        var nextMosfet = view.getInt16(3, false) / 10.0
        var nextMotor = view.getInt16(5, false) / 10.0
        var nextCount = view.getUint32(7, false)
        if (!isFinite(nextVoltage) || !isFinite(nextMosfet) || !isFinite(nextMotor) || nextVoltage <= 0)
            return
        // The query counter saturates in the package. Ignore duplicate snapshots.
        if (hasSample && (nextCount === queryCount || (fresh && nextCount < queryCount)))
            return

        voltage = nextVoltage
        mosfetTemp = nextMosfet
        motorTemp = nextMotor
        queryCount = nextCount
        hasSample = true
        fresh = true
        staleTimer.restart()
    }

    Connections {
        target: root.commands
        function onCustomAppDataReceived(data) { root.receive(data) }
    }
    Connections {
        target: VescIf
        function onPortConnectedChanged() {
            root.connected = VescIf.isPortConnected()
            root.clearReadings()
        }
    }

    Timer {
        interval: 500
        repeat: true
        triggeredOnStart: true
        running: root.connected && root.visible
        onTriggered: root.poll()
    }
    Timer {
        id: staleTimer
        interval: 1800
        onTriggered: root.fresh = false
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 16
        spacing: 12

        RowLayout {
            Layout.fillWidth: true
            spacing: 10

            ColumnLayout {
                Layout.fillWidth: true
                spacing: 2
                Text {
                    text: "Drive monitor"
                    color: root.ink
                    font.pixelSize: 20
                    font.bold: true
                }
                Text {
                    text: "Live controller telemetry"
                    color: root.muted
                    font.pixelSize: 12
                }
            }

            Rectangle {
                Layout.preferredWidth: statusLabel.implicitWidth + 22
                Layout.preferredHeight: 30
                radius: 15
                color: root.fresh ? "#143329" : (root.connected ? "#332817" : "#351d20")
                border.color: root.accent
                border.width: 1
                RowLayout {
                    anchors.centerIn: parent
                    spacing: 7
                    Rectangle {
                        Layout.preferredWidth: 7
                        Layout.preferredHeight: 7
                        radius: 4
                        color: root.accent
                    }
                    Text {
                        id: statusLabel
                        text: !root.connected ? "OFFLINE" : root.fresh ? "LIVE" : root.hasSample ? "STALE" : "WAITING"
                        color: root.accent
                        font.pixelSize: 11
                        font.bold: true
                        font.letterSpacing: 0.8
                    }
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 1
            color: "#26343d"
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 170
            radius: 12
            color: "#17242c"
            border.color: "#2a3a44"
            border.width: 1

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 16
                spacing: 9
                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        Layout.fillWidth: true
                        text: "PACK VOLTAGE"
                        color: root.muted
                        font.pixelSize: 12
                        font.bold: true
                        font.letterSpacing: 1.1
                    }
                    Text {
                        text: root.hasSample ? "DC BUS" : "NO SAMPLE"
                        color: root.muted
                        font.pixelSize: 10
                        font.bold: true
                        font.letterSpacing: 0.7
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 7
                    Text {
                        text: root.hasSample ? root.voltage.toFixed(2) : "—"
                        color: root.fresh ? root.ink : root.muted
                        font.pixelSize: 42
                        font.weight: Font.DemiBold
                        font.family: "Roboto"
                    }
                    Text {
                        text: "V"
                        color: root.muted
                        font.pixelSize: 18
                        Layout.alignment: Qt.AlignBottom
                        Layout.bottomMargin: 7
                    }
                    Item { Layout.fillWidth: true }
                }

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 10
                    radius: 5
                    color: "#0d151b"
                    border.color: "#30414c"
                    Rectangle {
                        width: root.hasSample ? parent.width * Math.max(0, Math.min(1, root.voltage / 100.0)) : 0
                        height: parent.height
                        radius: parent.radius
                        color: root.fresh ? root.mint : "#687984"
                    }
                }
                RowLayout {
                    Layout.fillWidth: true
                    Text { text: "0 V"; color: root.muted; font.pixelSize: 10 }
                    Item { Layout.fillWidth: true }
                    Text { text: "100 V"; color: root.muted; font.pixelSize: 10 }
                }
            }
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: 10
            Repeater {
                model: [
                    { title: "MOTOR", value: root.motorTemp, accent: "#79b8ff" },
                    { title: "MOSFET", value: root.mosfetTemp, accent: "#ffad70" }
                ]
                delegate: Rectangle {
                    required property var modelData
                    Layout.fillWidth: true
                    Layout.preferredHeight: 104
                    radius: 10
                    color: "#17242c"
                    border.color: "#2a3a44"
                    border.width: 1

                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 7
                        Text {
                            text: modelData.title + " TEMP"
                            color: root.muted
                            font.pixelSize: 11
                            font.bold: true
                            font.letterSpacing: 0.8
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            spacing: 3
                            Text {
                                text: root.hasSample ? Number(modelData.value).toFixed(1) : "—"
                                color: root.fresh ? modelData.accent : root.muted
                                font.pixelSize: 30
                                font.bold: true
                            }
                            Text {
                                text: "°C"
                                color: root.muted
                                font.pixelSize: 13
                                Layout.alignment: Qt.AlignBottom
                                Layout.bottomMargin: 5
                            }
                            Item { Layout.fillWidth: true }
                        }
                    }
                }
            }
        }

        Item { Layout.fillHeight: true }

        Text {
            Layout.fillWidth: true
            text: !root.connected ? "Connect to a controller to begin monitoring." :
                  !root.hasSample ? "Waiting for a valid status reply…" :
                  root.fresh ? "Read-only telemetry  ·  sample %1".arg(root.queryCount) :
                  "Telemetry timed out  ·  waiting for a fresh reply…"
            color: root.fresh ? root.muted : root.accent
            font.pixelSize: 12
            horizontalAlignment: Text.AlignHCenter
            elide: Text.ElideRight
        }
    }
}
