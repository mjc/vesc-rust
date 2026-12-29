import QtQuick 2.15

Item {
    property string pkgName: "Float Out Boy"
    property string pkgDescriptionMd: "README.md"
    property string pkgLisp: "code.lisp"
    property string pkgQml: "ui.qml"
    property bool pkgQmlIsFullscreen: false
    property string pkgOutput: "Float-Out-Boy-0.1.0.vescpkg"
    property string icon: "resources/icon.svg"
    property string iconLight: "resources/icon_light.svg"

    function isCompatible (fwRxParams) {
        if (fwRxParams.hwTypeStr().toLowerCase() != "vesc") {
            return false;
        }

        return true;
    }
}
