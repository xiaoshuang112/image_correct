import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."
Item {
    id: page
    property var controller
    property bool locked: false
    signal leave()
    property int tab: 0
    property int camSubTab: 0
    readonly property bool dualMode: !!controller && controller.dualCameraMode
    onDualModeChanged: {
        if (!dualMode) camSubTab = 0
    }
    property string cameraIp: ""
    property string robotIp: ""
    property string robotSpeed: ""
    property string previewWidth: ""
    property string previewHeight: ""
    property string previewExposure: ""
    property string undistortionProjection: ""
    property string imageSaveFormat: "jpg"
    readonly property var projectionPolicies: ["opencv_alpha1_v1", "square_pixels_v1"]
    property string camera2Ip: ""
    property string camera2Sn: ""
    property string preview2Width: ""
    property string preview2Height: ""
    property string preview2Exposure: ""
    property string camera2Gain: ""
    property var savedDraft: ({})
    property int revision: 0
    property bool loaded: false
    property string feedback: ""
    readonly property var draft: {
        var dependency = revision
        var exposures = []
        for (var i = 0; i < exposureSlots.count; ++i) {
            var value = exposureSlots.get(i).value.trim()
            if (value !== "") exposures.push(value)
        }
        return {cameraIp: cameraIp, robotIp: robotIp, robotSpeedMmS: robotSpeed,
            previewWidth: previewWidth, previewHeight: previewHeight,
            cameraExposureUs: previewExposure, exposureList: exposures.join(","),
            undistortionProjection: undistortionProjection, imageSaveFormat: imageSaveFormat}
    }
    readonly property var camera2Draft: {
        var dependency = revision
        var exposures2 = []
        for (var j = 0; j < exposure2Slots.count; ++j) {
            var v2 = exposure2Slots.get(j).value.trim()
            if (v2 !== "") exposures2.push(v2)
        }
        return {camera2Ip: camera2Ip, camera2Sn: camera2Sn,
            preview2Width: preview2Width, preview2Height: preview2Height,
            camera2ExposureUs: preview2Exposure, camera2Gain: camera2Gain, exposure2List: exposures2.join(",")}
    }
    function settingsValues(includeCamera2) {
        return includeCamera2 ? Object.assign({}, draft, camera2Draft) : draft
    }
    readonly property int dirtyCount: {
        var values = settingsValues(dualMode)
        var count = 0
        for (var key in values) if (String(values[key]) !== String(savedDraft[key])) ++count
        return loaded ? count : 0
    }
    readonly property bool dirty: dirtyCount > 0
    function exposureListError(list) {
        var values = list.split(",").filter(function(v) { return v !== "" })
        if (values.length < 2 || values.length > 5) return "融合曝光应包含 2～5 个数值，未写入配置"
        var seen = {}
        for (var i = 0; i < values.length; ++i) {
            var n = Number(values[i])
            if (!/^\d+$/.test(values[i]) || !isFinite(n) || n < 1 || n > 1000000 || seen[n])
                return "融合曝光应为不同的正整数（1～1000000 μs），未写入配置"
            seen[n] = true
        }
        return ""
    }
    function restoreDefaultExposures(model) {
        if (locked) return
        var defaults = ["5000", "8500", "14500", "25000", ""]
        for (var i = 0; i < model.count; ++i) model.setProperty(i, "value", defaults[i])
        ++revision
    }
    readonly property string exposureError: exposureListError(draft.exposureList)
    readonly property string exposure2Error: dualMode ? exposureListError(camera2Draft.exposure2List) : ""
    function reload() {
        loaded = false
        cameraIp = controller.cameraIp; robotIp = controller.robotIp
        robotSpeed = String(controller.robotSpeedMmS)
        previewWidth = String(controller.previewWidth); previewHeight = String(controller.previewHeight)
        previewExposure = String(controller.cameraExposureUs)
        undistortionProjection = controller.undistortionProjection
        imageSaveFormat = controller.imageSaveFormat
        camera2Ip = controller.camera2Ip
        camera2Sn = controller.camera2Sn
        preview2Width = String(controller.preview2Width)
        preview2Height = String(controller.preview2Height)
        preview2Exposure = String(controller.camera2ExposureUs)
        camera2Gain = String(controller.camera2Gain)
        var values = controller.exposureList.split(/[,，;\s]+/).filter(function(v) { return v !== "" })
        for (var i = 0; i < exposureSlots.count; ++i) exposureSlots.setProperty(i, "value", i < values.length ? values[i] : "")
        var values2 = controller.exposure2List.split(/[,，;\s]+/).filter(function(v) { return v !== "" })
        for (var k = 0; k < exposure2Slots.count; ++k) exposure2Slots.setProperty(k, "value", k < values2.length ? values2[k] : "")
        ++revision
        savedDraft = settingsValues(true)
        loaded = true; feedback = "配置已载入，编辑后点击「保存配置」"
    }
    function requestLeave() { if (locked) return; if (dirty) leaveConfirm.open(); else leave() }
    function save() {
        if (locked) return
        if (exposureError) { feedback = exposureError; return }
        if (exposure2Error) { feedback = "相机 2 " + exposure2Error; return }
        feedback = "正在保存配置…"
        controller.applySettings(settingsValues(dualMode))
    }
    Connections {
        target: page.controller
        function onSettingsFinished(error) {
            if (error) { page.feedback = error; return }
            page.reload(); page.feedback = "配置已保存"
        }
    }
    Component.onCompleted: reload()
    ListModel {
        id: exposureSlots
        ListElement { value: "" }
        ListElement { value: "" }
        ListElement { value: "" }
        ListElement { value: "" }
        ListElement { value: "" }
    }
    ListModel {
        id: exposure2Slots
        ListElement { value: "" }
        ListElement { value: "" }
        ListElement { value: "" }
        ListElement { value: "" }
        ListElement { value: "" }
    }
    // Size the form in logical pixels so text and input hit areas grow together.
    readonly property real formScale: Math.max(1, Math.min(1.7, width / 1200, height / 760))
    function px(value) { return Math.round(value * formScale) }
    readonly property int headingSize: px(19)
    readonly property int labelSize: px(width < 1000 ? 12 : 13)
    readonly property int detailSize: px(11)
    readonly property int cardPadding: px(width < 1000 ? 18 : 24)
    readonly property int cardGap: 2 * px(8)

    component FormField: CollectField {
        implicitHeight: page.px(42)
        font.pixelSize: page.px(15)
        leftPadding: page.px(12); rightPadding: leftPadding
    }
    component FormSelector: CompactSelector {
        implicitHeight: page.px(40)
        font.pixelSize: page.labelSize
        optionHeight: implicitHeight
    }
    component FormButton: CollectButton {
        implicitHeight: page.px(36)
        font.pixelSize: page.labelSize
        leftPadding: page.px(12)
    }

    ColumnLayout {
        anchors.fill: parent; spacing: 0
        // TOP HEADER WITH CENTERED SEGMENTED TABS
        Rectangle {
            color: Theme.surface; Layout.fillWidth: true; Layout.preferredHeight: page.px(58)
            Rectangle { anchors.left: parent.left; anchors.right: parent.right; anchors.bottom: parent.bottom; height: 1; color: Theme.hairline }
            RowLayout {
                anchors.fill: parent; anchors.leftMargin: page.px(16); anchors.rightMargin: anchors.leftMargin; spacing: page.px(12)
                FormButton {
                    objectName: "settingsBackButton"; text: "← 返回采集"
                    enabled: !page.locked; onClicked: page.requestLeave()
                }
                HmiText {
                    visible: page.width >= 900; text: "系统设置"; color: Theme.ink
                    font.pixelSize: page.px(Theme.title); font.weight: Font.DemiBold
                }
                Item { Layout.fillWidth: true }
                Rectangle {
                    visible: page.dirty; Layout.preferredHeight: page.px(24); implicitWidth: dirtyLbl.implicitWidth + page.px(14); radius: height / 2
                    color: Theme.warningSoft; border.width: 1; border.color: Theme.warningLine
                    HmiText { id: dirtyLbl; anchors.centerIn: parent; text: page.dirtyCount + " 项未保存"; font.pixelSize: page.detailSize; color: Theme.warningText }
                }
                HmiText {
                    visible: !page.dirty && page.width >= 900
                    text: appVersion + " · " + appGitCommit; font.family: Theme.mono; font.pixelSize: page.detailSize; color: Theme.ink3
                }
            }
            // Segmented Tab Switcher
            Rectangle {
                anchors.centerIn: parent
                height: tabRow.implicitHeight + 6; width: tabRow.implicitWidth + 6
                radius: 8; color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                RowLayout {
                    id: tabRow; anchors.centerIn: parent; spacing: 2
                    Repeater {
                        model: ["设备连接", "成像与曝光", "存储与诊断"]
                        FormButton {
                            objectName: "settingsTab" + index; text: modelData
                            segmented: true; implicitHeight: page.px(30)
                            leftPadding: page.width < 820 ? 8 : page.px(16)
                            selected: page.tab === index
                            onClicked: page.tab = index
                        }
                    }
                }
            }
        }

        // SCROLLABLE TWO-COLUMN CARD DECK
        ScrollView {
            id: scroll
            // The viewport size comes from the page, independently of the scrollable cards.
            implicitHeight: 0
            objectName: "settingsScroll"
            Layout.fillWidth: true; Layout.fillHeight: true
            clip: true; contentWidth: availableWidth
            ScrollBar.horizontal.policy: ScrollBar.AlwaysOff
            Item {
                width: scroll.availableWidth
                implicitHeight: Math.max(scroll.availableHeight, pair.height + 32)
                Item {
                    id: pair
                    width: Math.min(parent.width - 32, Math.round(parent.width * 0.4 + 80) * 2, 2048)
                    x: Math.round((parent.width - width) / 2)
                    y: Math.round((parent.height - height) / 2)
                    // Reserve the tallest tab so switching only changes the visible form without flicker.
                    readonly property int formHeight: Math.max(leftContent.requiredHeight, rightContent.requiredHeight)
                    height: Math.max(formHeight + 2 * page.cardPadding, Math.min(page.px(450), scroll.availableHeight - 32))
                    // LEFT CARD
                    CollectCard {
                        objectName: "settingsLeftCard"; width: (parent.width - page.cardGap) / 2; height: parent.height; padding: page.cardPadding
                        Column {
                            id: leftContent; width: parent.width; spacing: page.px(18)
                            readonly property real deviceHeight: page.dualMode
                                ? Math.max(camera1DeviceFields.implicitHeight, camera2DeviceFields.implicitHeight)
                                : camera1DeviceFields.implicitHeight
                            readonly property real requiredHeight: leftHeaderRow.height + spacing
                                + Math.max(deviceHeight, imagingSettings.implicitHeight, storageSettings.implicitHeight)
                            RowLayout {
                                id: leftHeaderRow; width: parent.width; height: page.px(32); spacing: page.px(8)
                                HmiText {
                                    text: ["相机配置", "预览与校正", "数据存储"][page.tab]
                                    color: Theme.ink; font.pixelSize: page.headingSize; font.weight: Font.DemiBold
                                    Layout.fillWidth: true
                                }
                                // Camera 1 | Camera 2 sub-tab switcher on Devices tab
                                Rectangle {
                                    visible: page.tab === 0 && page.dualMode
                                    Layout.preferredHeight: camSubRow.implicitHeight + 6; implicitWidth: camSubRow.implicitWidth + 6
                                    radius: 7; color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                                    RowLayout {
                                        id: camSubRow; anchors.centerIn: parent; spacing: 2
                                        FormButton {
                                            objectName: "settingsCam1SubTab"; text: "相机 1"; segmented: true
                                            implicitHeight: page.px(26)
                                            selected: page.camSubTab === 0; onClicked: page.camSubTab = 0
                                        }
                                        FormButton {
                                            objectName: "settingsCam2SubTab"; text: "相机 2"; segmented: true
                                            implicitHeight: page.px(26)
                                            selected: page.camSubTab === 1; onClicked: page.camSubTab = 1
                                        }
                                    }
                                }
                            }

                            // TAB 0 - Camera 1 Device Fields
                            Column {
                                id: camera1DeviceFields; visible: page.tab === 0 && page.camSubTab === 0; width: parent.width; spacing: page.px(12)
                                HmiText { text: "相机 1 IP"; font.pixelSize: page.labelSize }
                                FormField { objectName: "cameraIpInput"; width: parent.width; text: page.cameraIp; enabled: !page.locked && !page.controller.cameraOpened; onTextChanged: page.cameraIp = text }
                                HmiText { visible: page.controller.cameraOpened; width: parent.width; text: "相机 1 已连接，断开后可编辑 IP 与分辨率"; color: Theme.warningText; font.pixelSize: page.detailSize }
                                HmiText { text: "相机 1 分辨率 · px"; font.pixelSize: page.labelSize; topPadding: page.px(12) }
                                RowLayout {
                                    width: parent.width; spacing: page.px(8)
                                    FormField { objectName: "resolutionWidthInput"; Layout.fillWidth: true; Layout.minimumWidth: 0; text: page.previewWidth; enabled: !page.locked && !page.controller.cameraOpened; onTextChanged: page.previewWidth = text }
                                    HmiText { text: "×"; font.pixelSize: page.labelSize; color: Theme.ink3 }
                                    FormField { objectName: "resolutionHeightInput"; Layout.fillWidth: true; Layout.minimumWidth: 0; text: page.previewHeight; enabled: !page.locked && !page.controller.cameraOpened; onTextChanged: page.previewHeight = text }
                                }
                                Rectangle {
                                    width: parent.width; height: page.px(36); radius: 6
                                    color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                                    HmiText { anchors.fill: parent; anchors.leftMargin: 10; anchors.rightMargin: 10; verticalAlignment: Text.AlignVCenter; elide: Text.ElideRight; wrapMode: Text.NoWrap; text: "后端：" + page.controller.cameraBackend + " · " + page.controller.cameraModel; font.family: Theme.mono; font.pixelSize: page.detailSize; color: Theme.ink2 }
                                }
                            }

                            // TAB 0 - Camera 2 Device Fields
                            Column {
                                id: camera2DeviceFields; visible: page.tab === 0 && page.dualMode && page.camSubTab === 1; width: parent.width; spacing: page.px(8)
                                HmiText { width: parent.width; text: "相机 2 IP（可选，与序列号二选一）"; font.pixelSize: page.labelSize }
                                FormField { objectName: "camera2IpInput"; width: parent.width; text: page.camera2Ip; placeholderText: "192.168.66.254"; enabled: !page.locked && !page.controller.camera2Opened; onTextChanged: page.camera2Ip = text }
                                HmiText { width: parent.width; text: "相机 2 序列号（可选）"; font.pixelSize: page.labelSize }
                                FormField { objectName: "camera2SnInput"; width: parent.width; text: page.camera2Sn; placeholderText: "如 DA1234567"; enabled: !page.locked && !page.controller.camera2Opened; onTextChanged: page.camera2Sn = text }
                                HmiText { visible: page.controller.camera2Opened; width: parent.width; text: "相机 2 已连接，断开后可编辑 IP、序列号、分辨率与增益"; color: Theme.warningText; font.pixelSize: page.detailSize }
                                RowLayout {
                                    width: parent.width; spacing: page.px(8)
                                    ColumnLayout {
                                        Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0; spacing: page.px(4)
                                        HmiText { text: "宽度 · px"; font.pixelSize: page.detailSize }
                                        FormField { objectName: "resolution2WidthInput"; Layout.fillWidth: true; Layout.minimumWidth: 0; text: page.preview2Width; enabled: !page.locked && !page.controller.camera2Opened; onTextChanged: page.preview2Width = text }
                                    }
                                    ColumnLayout {
                                        Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0; spacing: page.px(4)
                                        HmiText { text: "高度 · px"; font.pixelSize: page.detailSize }
                                        FormField { objectName: "resolution2HeightInput"; Layout.fillWidth: true; Layout.minimumWidth: 0; text: page.preview2Height; enabled: !page.locked && !page.controller.camera2Opened; onTextChanged: page.preview2Height = text }
                                    }
                                    ColumnLayout {
                                        Layout.preferredWidth: page.px(84); Layout.minimumWidth: 64; spacing: page.px(4)
                                        HmiText { text: "增益"; font.pixelSize: page.detailSize }
                                        FormField { objectName: "camera2GainInput"; Layout.fillWidth: true; Layout.minimumWidth: 0; text: page.camera2Gain; enabled: !page.locked && !page.controller.camera2Opened; onTextChanged: page.camera2Gain = text }
                                    }
                                }
                            }

                            // TAB 1 - Preview Exposure & Undistortion
                            Column {
                                id: imagingSettings; visible: page.tab === 1; width: parent.width; spacing: page.px(10)
                                RowLayout {
                                    width: parent.width; spacing: page.px(10)
                                    ColumnLayout {
                                        Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0; spacing: page.px(4)
                                        HmiText { text: "相机 1 预览曝光 · μs"; font.pixelSize: page.labelSize }
                                        FormField { objectName: "previewExposureInput"; Layout.fillWidth: true; Layout.minimumWidth: 0; text: page.previewExposure; enabled: !page.locked; onTextChanged: page.previewExposure = text }
                                    }
                                    ColumnLayout {
                                        visible: page.dualMode
                                        Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0; spacing: page.px(4)
                                        HmiText { text: "相机 2 预览曝光 · μs"; font.pixelSize: page.labelSize }
                                        FormField { objectName: "preview2ExposureInput"; Layout.fillWidth: true; Layout.minimumWidth: 0; text: page.preview2Exposure; enabled: !page.locked; onTextChanged: page.preview2Exposure = text }
                                    }
                                }
                                HmiText { width: parent.width; text: "预览曝光独立于融合序列，保存后生效（1～10000000 μs）。"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                Rectangle { width: parent.width; height: 1; color: Theme.hairline }
                                HmiText { text: "去畸变投影"; font.pixelSize: page.labelSize }
                                FormSelector {
                                    objectName: "undistortionProjectionSelector"
                                    width: parent.width
                                    enabled: !page.locked
                                    model: ["历史全视野", "生产 · 方形像素"]
                                    currentIndex: page.projectionPolicies.indexOf(page.undistortionProjection)
                                    onActivated: page.undistortionProjection = page.projectionPolicies[index]
                                }
                                FormButton {
                                    objectName: "undistortionButton"; width: parent.width
                                    positive: page.controller.undistortionEnabled
                                    text: page.controller.undistortionEnabled ? "相机 1 去畸变已启用" : "启用相机 1 去畸变"
                                    enabled: !page.locked && page.controller.cameraOpened && (page.controller.undistortionReady || page.controller.undistortionEnabled)
                                    onClicked: page.controller.toggleUndistortion()
                                }
                                HmiText { objectName: "undistortionStatus"; width: parent.width; text: page.controller.undistortionStatus; font.pixelSize: page.detailSize; color: page.controller.undistortionReady ? Theme.okText : Theme.ink3 }
                                FormButton {
                                    objectName: "undistortion2Button"; width: parent.width
                                    visible: page.dualMode
                                    positive: page.controller.undistortion2Enabled
                                    text: page.controller.undistortion2Enabled ? "相机 2 去畸变已启用" : "启用相机 2 去畸变"
                                    enabled: !page.locked && page.controller.camera2Opened && (page.controller.undistortion2Ready || page.controller.undistortion2Enabled)
                                    onClicked: page.controller.toggleUndistortion2()
                                }
                                HmiText { objectName: "undistortion2Status"; visible: page.dualMode; width: parent.width; text: page.controller.undistortion2Status; font.pixelSize: page.detailSize; color: page.controller.undistortion2Ready ? Theme.okText : Theme.ink3 }
                                HmiText {
                                    width: parent.width; wrapMode: Text.WordWrap; font.pixelSize: page.detailSize; color: Theme.ink3
                                    text: page.undistortionProjection === "square_pixels_v1"
                                        ? "投影保存后应用到所有相机。生产采集前需启用各路去畸变。"
                                        : "投影和曝光保存后生效。去畸变开关即时生效。"
                                }
                            }

                            // TAB 2 - Storage
                            Column {
                                id: storageSettings; visible: page.tab === 2; width: parent.width; spacing: page.px(12)
                                RowLayout {
                                    width: parent.width; spacing: page.px(12)
                                    HmiText { text: "图片保存格式"; font.pixelSize: page.labelSize }
                                    FormSelector {
                                        objectName: "imageSaveFormatSelector"
                                        Layout.fillWidth: true
                                        enabled: !page.locked
                                        model: ["JPG", "PNG"]
                                        currentIndex: page.imageSaveFormat === "png" ? 1 : 0
                                        onActivated: page.imageSaveFormat = model[index].toLowerCase()
                                    }
                                }
                                HmiText { width: parent.width; text: "JPG 文件较小，PNG 保留完整像素。"; font.pixelSize: page.detailSize; color: Theme.ink3; wrapMode: Text.WordWrap }
                                Rectangle {
                                    width: parent.width; height: page.px(40); radius: 6
                                    color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                                    HmiText {
                                        anchors.fill: parent; anchors.leftMargin: 12; anchors.rightMargin: 12
                                        verticalAlignment: Text.AlignVCenter; color: Theme.ink; font.family: Theme.mono; font.pixelSize: page.labelSize
                                        text: "图片 " + page.controller.savedImageCount +
                                            (page.controller.savedGroupCount > 0 ? "（" + page.controller.savedGroupCount + " 组）" : "") +
                                            "   ·   TCP 点位 " + page.controller.savedPoseCount
                                    }
                                }
                                Column {
                                    width: parent.width; spacing: page.px(4)
                                    HmiText { text: "保存根目录"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                    Rectangle {
                                        width: parent.width; height: outDirText.implicitHeight + page.px(8) * 2; radius: 6
                                        color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                                        HmiText { id: outDirText; anchors.fill: parent; anchors.margins: page.px(8); text: page.controller.outputDirectory; font.family: Theme.mono; font.pixelSize: page.detailSize; color: Theme.ink; wrapMode: Text.WrapAnywhere }
                                    }
                                }
                                FormButton { objectName: "collectionFolderButton"; text: "打开图片目录"; onClicked: page.controller.openCollectionFolder() }
                                HmiText { width: parent.width; text: page.controller.lastCapturePath || "尚未保存图片"; font.pixelSize: page.detailSize; font.family: Theme.mono; color: Theme.ink3; wrapMode: Text.WrapAnywhere }
                                HmiText { visible: page.controller.lastCapturePath2 !== ""; width: parent.width; text: "相机 2：" + page.controller.lastCapturePath2; font.pixelSize: page.detailSize; font.family: Theme.mono; color: Theme.ink3; wrapMode: Text.WrapAnywhere }
                                HmiText { width: parent.width; text: "保存保留原图、融合图、校正图及位姿 JSON；预览十字线不写入图片。"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                            }
                        }
                    }

                    // RIGHT CARD
                    CollectCard {
                        objectName: "settingsRightCard"; width: (parent.width - page.cardGap) / 2; height: parent.height; padding: page.cardPadding; x: width + page.cardGap
                        Column {
                            id: rightContent; width: parent.width; spacing: page.px(18)
                            readonly property real requiredHeight: rightHeading.height + spacing
                                + Math.max(robotSettings.implicitHeight, fusionSettings.implicitHeight, diagnosticSettings.implicitHeight)
                            HmiText { id: rightHeading; height: page.px(32); verticalAlignment: Text.AlignVCenter; text: ["机器人配置", "融合曝光序列", "诊断与标定"][page.tab]; color: Theme.ink; font.pixelSize: page.headingSize; font.weight: Font.DemiBold }

                            // TAB 0 - Robot Settings
                            Column {
                                id: robotSettings; visible: page.tab === 0; width: parent.width; spacing: page.px(12)
                                HmiText { text: "机器人 IP"; font.pixelSize: page.labelSize }
                                FormField { objectName: "robotIpInput"; width: parent.width; text: page.robotIp; enabled: !page.locked && !page.controller.robotConnected; onTextChanged: page.robotIp = text }
                                HmiText { visible: page.controller.robotConnected; width: parent.width; text: "机器人已连接，断开后可编辑 IP"; color: Theme.warningText; font.pixelSize: page.detailSize }
                                HmiText { text: "自动采集移动速度 · mm/s"; font.pixelSize: page.labelSize; topPadding: page.px(12) }
                                FormField {
                                    objectName: "robotSpeedInput"; width: parent.width
                                    text: page.robotSpeed; enabled: !page.locked
                                    validator: IntValidator { bottom: 1; top: 1000 }
                                    onTextChanged: page.robotSpeed = text
                                }
                                HmiText { width: parent.width; text: "范围 1～1000 mm/s，用于九点及按配置自动采图；手动示教速度在主页面实时设置。"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                HmiText { width: parent.width; text: "返回采集主页可切换 TCP 工具、查看实时位姿或微调坐标。"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                            }

                            // TAB 1 - Horizontal 5-Column Exposure Sequences
                            Column {
                                id: fusionSettings; visible: page.tab === 1; width: parent.width; spacing: page.px(10)
                                HmiText { width: parent.width; text: "按输入顺序采集 2～5 档，空白档位不参与融合（单位 μs）。"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                // Cam 1 Sequence
                                RowLayout {
                                    width: parent.width
                                    HmiText { text: "相机 1 融合序列"; font.pixelSize: page.labelSize; font.weight: Font.DemiBold; color: Theme.ink }
                                    Item { Layout.fillWidth: true }
                                    HmiText {
                                        text: "恢复默认四档"; font.pixelSize: page.detailSize; color: Theme.accent
                                        opacity: page.locked ? 0.4 : 1
                                        MouseArea { anchors.fill: parent; enabled: !page.locked; cursorShape: Qt.PointingHandCursor; onClicked: page.restoreDefaultExposures(exposureSlots) }
                                    }
                                }
                                RowLayout {
                                    width: parent.width; spacing: page.px(6)
                                    Repeater {
                                        model: exposureSlots
                                        ColumnLayout {
                                            Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0; spacing: page.px(3)
                                            HmiText { Layout.fillWidth: true; horizontalAlignment: Text.AlignHCenter; text: "#" + (index + 1); font.family: Theme.mono; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                            FormField {
                                                objectName: index === 0 ? "exposureInput" : "exposureInput" + (index + 1)
                                                Layout.fillWidth: true; Layout.minimumWidth: 0; leftPadding: 4
                                                horizontalAlignment: TextInput.AlignHCenter; font.pixelSize: page.labelSize
                                                text: value; placeholderText: "可选"; enabled: !page.locked; invalid: page.exposureError !== ""
                                                onTextChanged: { if (page.loaded) { exposureSlots.setProperty(index, "value", text); ++page.revision } }
                                            }
                                        }
                                    }
                                }
                                HmiText { objectName: "exposureError"; visible: page.exposureError !== ""; width: parent.width; text: page.exposureError; color: Theme.danger; font.pixelSize: page.detailSize }

                                Rectangle { visible: page.dualMode; width: parent.width; height: 1; color: Theme.hairline }

                                // Cam 2 Sequence
                                RowLayout {
                                    visible: page.dualMode; width: parent.width
                                    HmiText { text: "相机 2 融合序列"; font.pixelSize: page.labelSize; font.weight: Font.DemiBold; color: Theme.ink }
                                    Item { Layout.fillWidth: true }
                                    HmiText {
                                        text: "恢复默认四档"; font.pixelSize: page.detailSize; color: Theme.accent
                                        opacity: page.locked ? 0.4 : 1
                                        MouseArea { anchors.fill: parent; enabled: !page.locked; cursorShape: Qt.PointingHandCursor; onClicked: page.restoreDefaultExposures(exposure2Slots) }
                                    }
                                }
                                RowLayout {
                                    visible: page.dualMode; width: parent.width; spacing: page.px(6)
                                    Repeater {
                                        model: exposure2Slots
                                        ColumnLayout {
                                            Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0; spacing: page.px(3)
                                            HmiText { Layout.fillWidth: true; horizontalAlignment: Text.AlignHCenter; text: "#" + (index + 1); font.family: Theme.mono; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                            FormField {
                                                objectName: index === 0 ? "exposure2Input" : "exposure2Input" + (index + 1)
                                                Layout.fillWidth: true; Layout.minimumWidth: 0; leftPadding: 4
                                                horizontalAlignment: TextInput.AlignHCenter; font.pixelSize: page.labelSize
                                                text: value; placeholderText: "可选"; enabled: !page.locked; invalid: page.exposure2Error !== ""
                                                onTextChanged: { if (page.loaded) { exposure2Slots.setProperty(index, "value", text); ++page.revision } }
                                            }
                                        }
                                    }
                                }
                                HmiText { objectName: "exposure2Error"; visible: page.exposure2Error !== ""; width: parent.width; text: page.exposure2Error; color: Theme.danger; font.pixelSize: page.detailSize }
                            }

                            // TAB 2 - Diagnostics
                            Column {
                                id: diagnosticSettings; visible: page.tab === 2; width: parent.width; spacing: page.px(12)
                                Rectangle {
                                    width: parent.width; height: page.px(40); radius: 6
                                    color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                                    HmiText { anchors.fill: parent; anchors.leftMargin: 12; anchors.rightMargin: 12; verticalAlignment: Text.AlignVCenter; text: "版本 " + appVersion + " · " + appGitCommit; font.family: Theme.mono; font.pixelSize: page.labelSize; color: Theme.ink }
                                }
                                Column {
                                    width: parent.width; spacing: page.px(4)
                                    HmiText { text: "相机 1 校正参数"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                    Rectangle {
                                        width: parent.width; height: he1Text.implicitHeight + page.px(8) * 2; radius: 6
                                        color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                                        HmiText { id: he1Text; anchors.fill: parent; anchors.margins: page.px(8); text: page.controller.handEyePath; font.family: Theme.mono; font.pixelSize: page.detailSize; color: Theme.ink2; wrapMode: Text.WrapAnywhere }
                                    }
                                }
                                Column {
                                    visible: page.dualMode
                                    width: parent.width; spacing: page.px(4)
                                    HmiText { text: "相机 2 校正参数"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                                    Rectangle {
                                        width: parent.width; height: he2Text.implicitHeight + page.px(8) * 2; radius: 6
                                        color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                                        HmiText { id: he2Text; anchors.fill: parent; anchors.margins: page.px(8); text: page.controller.handEyePath2; font.family: Theme.mono; font.pixelSize: page.detailSize; color: Theme.ink2; wrapMode: Text.WrapAnywhere }
                                    }
                                }
                                FormButton { objectName: "diagnosticFolderButton"; text: "打开日志目录"; onClicked: page.controller.openDiagnosticFolder() }
                                HmiText { width: parent.width; text: "完整运行日志保留在诊断目录，主页面显示实时状态与最近结果。"; font.pixelSize: page.detailSize; color: Theme.ink3 }
                            }
                        }
                    }
                }
            }
        }

        // STICKY BOTTOM FOOTER
        Rectangle {
            objectName: "settingsFooter"; Layout.fillWidth: true; Layout.preferredHeight: page.px(62); color: Theme.surface
            Rectangle { anchors.left: parent.left; anchors.right: parent.right; anchors.top: parent.top; height: 1; color: Theme.hairline }
            RowLayout {
                anchors.fill: parent; anchors.leftMargin: page.px(16); anchors.rightMargin: anchors.leftMargin; spacing: page.px(10)
                HmiText {
                    objectName: "settingsFeedback"; Layout.fillWidth: true; font.pixelSize: page.labelSize
                    elide: Text.ElideRight; wrapMode: Text.NoWrap
                    text: page.controller.settingsSaving ? "正在保存配置，请稍候…"
                        : page.locked ? "操作进行中，设置已锁定"
                        : page.feedback + (page.dirty ? " · " + page.dirtyCount + " 项未保存" : "")
                    color: page.dirty ? Theme.warningText : Theme.ink2
                }
                FormButton { objectName: "resetSettingsButton"; text: "还原编辑"; quiet: true; enabled: page.dirty && !page.locked; onClicked: page.reload() }
                FormButton { objectName: "saveSettingsButton"; text: page.controller.settingsSaving ? "保存中…" : "保存配置"; primary: true; Layout.preferredWidth: page.px(132); enabled: !page.locked && page.dirty; onClicked: page.save() }
            }
        }
    }

    Dialog {
        id: leaveConfirm; objectName: "dirtySettingsDialog"; anchors.centerIn: parent; width: Math.min(460, page.width - 32); modal: true
        header: HmiText { objectName: "dirtyDialogTitle"; text: leaveConfirm.title; color: Theme.ink; font.pixelSize: Theme.appTitle; font.weight: Font.DemiBold; padding: 18 }
        title: "配置尚未保存"; closePolicy: Popup.CloseOnEscape
        background: Rectangle { color: Theme.surface; radius: Theme.radiusCard; border.color: Theme.hairlineStrong }
        contentItem: ColumnLayout {
            spacing: 14
            HmiText { text: "离开将放弃本次编辑。"; Layout.fillWidth: true; font.pixelSize: Theme.body }
            RowLayout {
                Item { Layout.fillWidth: true }
                CollectButton { objectName: "keepSettingsButton"; small: true; text: "继续编辑"; onClicked: leaveConfirm.close() }
                CollectButton { objectName: "discardSettingsButton"; small: true; text: "放弃并返回"; danger: true; solidDanger: true; onClicked: { leaveConfirm.close(); page.reload(); page.leave() } }
            }
        }
    }
}
