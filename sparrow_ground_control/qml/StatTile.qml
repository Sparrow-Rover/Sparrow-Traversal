import QtQuick
import QtQuick.Layouts

// One headline number with its label. tone: "" | "ok" | "warn" | "bad"
Rectangle {
    id: s
    property string label: ""
    property string value: ""
    property string tone: ""
    property string unit: ""
    Layout.fillWidth: true; implicitHeight: 58; radius: Theme.rSm; color: Theme.bg0; border.color: tone === "bad" ? Theme.bad : Theme.lineSoft
    Column { anchors.fill: parent; anchors.margins: Theme.s3; spacing: 2
        Text { text: s.label; color: Theme.textFaint; font.pixelSize: Theme.fCaption }
        Row { spacing: 4
            Text { text: s.value; font.pixelSize: Theme.fNumber; font.weight: Font.DemiBold
                color: s.tone === "bad" ? Theme.bad : s.tone === "warn" ? Theme.warn : Theme.text }
            Text { visible: s.unit !== ""; text: s.unit; color: Theme.textDim; font.pixelSize: Theme.fBody; anchors.baseline: parent.children[0].baseline }
        } }
}
