package
{
    import flash.display.Sprite;
    import flash.display.Stage;
    import flash.events.MouseEvent;
    import flash.geom.Point;
    import flash.text.TextField;
    import flash.utils.getTimer;

    // The native side owns every value. This draws the rows it reports and sends back what the player does.
    public final class BodyMenuPanel extends Sprite
    {
        private static const LEFT:int = 124;
        private static const TOP:int = 116;
        private static const ROW_WIDTH:int = 704;
        private static const ROW_HEIGHT:int = 56;
        private static const ROW_STEP:int = 60;
        private static const HEADING_HEIGHT:int = 34;
        private static const GAP:int = 10;

        private static const CONTROL_LEFT:int = 300;
        private static const TRACK_LEFT:int = 316;
        private static const TRACK_WIDTH:int = 268;

        private static const VIEW_LEFT:int = 876;
        private static const VIEW_WIDTH:int = 920;
        private static const VIEW_HEIGHT:int = 824;

        private static const NOTHING:int = 0;
        private static const VIEW:int = 1;
        private static const SLIDER:int = 2;

        private var code:Object;
        private var closed:Function;

        private var entries:Array = [];
        private var rows:Array = [];
        private var selected:int = -1;
        private var hint:TextField, notice:TextField, legend:TextField, message:TextField;
        private var viewport:Sprite;
        private var showingPad:Object = null;
        private var ready:Boolean;

        private var yaw:Number = 0;
        private var zoom:Number = 1;
        private var dragging:int = NOTHING;
        private var dragStage:Stage;
        private var lastX:Number = 0;
        private var held:String = "";
        private var repeatAt:int;
        private var lastFrame:int;
        private var acceptHeld:Boolean;

        public function BodyMenuPanel(nativeCode:Object, onClosed:Function)
        {
            code = nativeCode;
            closed = onClosed;
            drawFrame();
            build();
            lastFrame = getTimer();
        }

        private function box(owner:Sprite, x:Number, y:Number, w:Number, h:Number, color:uint, alpha:Number = 1):void
        {
            owner.graphics.beginFill(color, alpha);
            owner.graphics.drawRect(x, y, w, h);
            owner.graphics.endFill();
        }

        private function field(owner:Sprite, text:String, x:int, y:int, w:int, size:int, color:uint, align:String = "left"):TextField
        {
            var label:TextField = BodyMenuStyle.field(text, x, y, w, size + 14, size, color);
            if (align != "left") BodyMenuStyle.align(label, align);
            owner.addChild(label);
            return label;
        }

        // Covers the screen except for the window that shows the character.
        private function drawFrame():void
        {
            var right:int = VIEW_LEFT + VIEW_WIDTH, bottom:int = TOP + VIEW_HEIGHT;
            box(this, -4096, -4096, 10112, 4096 + TOP, BodyMenuStyle.ink);
            box(this, -4096, TOP, 4096 + VIEW_LEFT, VIEW_HEIGHT, BodyMenuStyle.ink);
            box(this, right, TOP, 6016 - right, VIEW_HEIGHT, BodyMenuStyle.ink);
            box(this, -4096, bottom, 10112, 4200, BodyMenuStyle.ink);
            box(this, LEFT, 99, right - LEFT, 2, BodyMenuStyle.line);
            box(this, LEFT, 958, right - LEFT, 2, BodyMenuStyle.line);
            box(this, VIEW_LEFT - 2, TOP - 2, VIEW_WIDTH + 4, 2, BodyMenuStyle.line);
            box(this, VIEW_LEFT - 2, bottom, VIEW_WIDTH + 4, 2, BodyMenuStyle.line);
            box(this, VIEW_LEFT - 2, TOP, 2, VIEW_HEIGHT, BodyMenuStyle.line);
            box(this, right, TOP, 2, VIEW_HEIGHT, BodyMenuStyle.line);
        }

        private function build():void
        {
            field(this, "OSF LOCOMOTION", LEFT, 15, ROW_WIDTH, BodyMenuStyle.SMALL_SIZE, BodyMenuStyle.accent);
            field(this, "Body and posture", LEFT, 42, ROW_WIDTH, BodyMenuStyle.TITLE_SIZE, BodyMenuStyle.text);
            notice = field(this, "", VIEW_LEFT, 56, VIEW_WIDTH, BodyMenuStyle.BODY_SIZE, BodyMenuStyle.muted);
            legend = field(this, "", VIEW_LEFT, 986, VIEW_WIDTH, BodyMenuStyle.SMALL_SIZE, BodyMenuStyle.muted, "center");
            hint = field(this, "", LEFT, 886, ROW_WIDTH, BodyMenuStyle.SMALL_SIZE, BodyMenuStyle.muted);
            hint.multiline = true;
            hint.wordWrap = true;
            hint.height = 70;

            viewport = new Sprite();
            viewport.name = "viewport";
            viewport.x = VIEW_LEFT;
            viewport.y = TOP;
            box(viewport, 0, 0, VIEW_WIDTH, VIEW_HEIGHT, BodyMenuStyle.panel);
            viewport.addEventListener(MouseEvent.MOUSE_DOWN, turnView);
            viewport.addEventListener(MouseEvent.MOUSE_WHEEL, wheel);
            addChild(viewport);
            message = field(viewport, "Loading your character...", 40, 390, VIEW_WIDTH - 80,
                BodyMenuStyle.BODY_SIZE, BodyMenuStyle.muted, "center");

            var back:Sprite = new Sprite();
            back.name = "back";
            back.x = LEFT;
            back.y = 976;
            back.mouseChildren = false;
            back.buttonMode = true;
            box(back, 0, 0, 195, 56, BodyMenuStyle.row);
            field(back, "BACK", 0, (56 - BodyMenuStyle.BODY_SIZE - 8) / 2, 195, BodyMenuStyle.BODY_SIZE, BodyMenuStyle.text, "center");
            back.addEventListener(MouseEvent.CLICK, backClick);
            addChild(back);
        }

        private function addEntry(index:int):void
        {
            var clip:Sprite = new Sprite();
            clip.name = "row" + index;
            clip.x = LEFT;
            clip.mouseChildren = false;
            clip.buttonMode = true;
            clip.addEventListener(MouseEvent.MOUSE_DOWN, pressRow);
            clip.addEventListener(MouseEvent.CLICK, clickRow);
            clip.addEventListener(MouseEvent.ROLL_OVER, rollRow);
            addChild(clip);

            var y:int = (ROW_HEIGHT - BodyMenuStyle.BODY_SIZE - 8) / 2;
            var size:int = BodyMenuStyle.BODY_SIZE;
            var color:uint = BodyMenuStyle.text;
            entries.push({
                clip: clip,
                heading: field(this, "", LEFT, 0, ROW_WIDTH, BodyMenuStyle.SMALL_SIZE, BodyMenuStyle.accent),
                label: field(clip, "", 14, y, CONTROL_LEFT - 20, size, color),
                less: field(clip, "<", CONTROL_LEFT, y, 48, size, color, "center"),
                choice: field(clip, "", CONTROL_LEFT + 48, y, ROW_WIDTH - CONTROL_LEFT - 96, size, color, "center"),
                more: field(clip, ">", ROW_WIDTH - 48, y, 48, size, color, "center"),
                value: field(clip, "", ROW_WIDTH - 112, y, 100, size, color, "right")
            });
        }

        private function layout():void
        {
            while (entries.length < rows.length) addEntry(entries.length);
            var y:int = TOP;
            for (var i:int = 0; i < rows.length; ++i) {
                var entry:Object = entries[i];
                entry.heading.visible = rows[i].heading.length > 0;
                if (entry.heading.visible) {
                    BodyMenuStyle.setText(entry.heading, rows[i].heading.toUpperCase());
                    entry.heading.y = y + HEADING_HEIGHT - BodyMenuStyle.SMALL_SIZE - 12;
                    y += HEADING_HEIGHT;
                } else if (i && isButton(i) && !isButton(i - 1)) {
                    y += GAP;
                }
                entry.clip.y = y;
                y += ROW_STEP;
            }
        }

        private function isSlider(i:int):Boolean { return rows[i].fraction >= 0; }
        private function isButton(i:int):Boolean { return !isSlider(i) && !rows[i].choice; }

        private function paint(i:int):void
        {
            var row:Object = rows[i], entry:Object = entries[i];
            var clip:Sprite = entry.clip;
            var active:Boolean = i == selected && row.enabled;
            var ink:uint = active ? BodyMenuStyle.selectionText : BodyMenuStyle.text;
            clip.graphics.clear();
            box(clip, 0, 0, ROW_WIDTH, ROW_HEIGHT, active ? BodyMenuStyle.selectionFill : BodyMenuStyle.row);
            clip.alpha = row.enabled ? 1 : 0.45;
            clip.mouseEnabled = row.enabled;

            for each (var label:TextField in [entry.label, entry.less, entry.choice, entry.more, entry.value]) {
                label.textColor = ink;
            }
            entry.less.visible = entry.choice.visible = entry.more.visible = row.choice;
            entry.value.visible = isSlider(i);
            BodyMenuStyle.fit(entry.label, row.label);
            if (row.choice) BodyMenuStyle.fit(entry.choice, row.text);
            if (!isSlider(i)) return;

            BodyMenuStyle.fit(entry.value, row.text);
            var middle:Number = ROW_HEIGHT / 2;
            var at:Number = TRACK_LEFT + row.fraction * TRACK_WIDTH;
            var origin:Number = TRACK_LEFT + row.origin * TRACK_WIDTH;
            box(clip, TRACK_LEFT, middle - 2, TRACK_WIDTH, 4, active ? BodyMenuStyle.muted : BodyMenuStyle.track);
            box(clip, Math.min(at, origin), middle - 2, Math.abs(at - origin), 4, BodyMenuStyle.accent);
            box(clip, origin - 1, middle - 8, 2, 16, active ? BodyMenuStyle.line : BodyMenuStyle.muted);
            box(clip, at - 5, middle - 12, 10, 24, active ? BodyMenuStyle.ink : BodyMenuStyle.text);
        }

        private function paintAll():void
        {
            for (var i:int = 0; i < rows.length; ++i) paint(i);
            BodyMenuStyle.setText(hint, selected >= 0 ? rows[selected].hint : "");
        }

        private function select(i:int):void
        {
            if (i == selected || !rows[i].enabled) return;
            selected = i;
            code.select(i);
            paintAll();
        }

        private function move(by:int):void
        {
            if (!rows.length) return;
            var next:int = selected;
            for (var i:int = 0; i < rows.length; ++i) {
                next = (next + by + rows.length) % rows.length;
                if (rows[next].enabled) break;
            }
            select(next);
        }

        private function rowOf(e:MouseEvent):int { return int(e.currentTarget.name.substr(3)); }

        private function rollRow(e:MouseEvent):void
        {
            if (!dragging) select(rowOf(e));
        }

        private function pressRow(e:MouseEvent):void
        {
            var i:int = rowOf(e);
            select(i);
            if (!isSlider(i) || e.localX < CONTROL_LEFT) return;
            beginDrag(SLIDER);
            slideTo(e);
        }

        private function clickRow(e:MouseEvent):void
        {
            var i:int = rowOf(e);
            if (isButton(i)) code.press(i);
            else if (rows[i].choice && e.localX >= CONTROL_LEFT) code.step(i, e.localX < (CONTROL_LEFT + ROW_WIDTH) / 2 ? -1 : 1);
        }

        private function slideTo(e:MouseEvent):void
        {
            var x:Number = entries[selected].clip.globalToLocal(new Point(e.stageX, e.stageY)).x;
            code.drag(selected, Math.max(0, Math.min(1, (x - TRACK_LEFT) / TRACK_WIDTH)));
        }

        private function turnView(e:MouseEvent):void
        {
            if (!ready) return;
            lastX = globalToLocal(new Point(e.stageX, e.stageY)).x;
            beginDrag(VIEW);
        }

        private function beginDrag(what:int):void
        {
            release();
            if (!stage) return;
            dragging = what;
            dragStage = stage;
            dragStage.addEventListener(MouseEvent.MOUSE_MOVE, drag, true);
            dragStage.addEventListener(MouseEvent.MOUSE_UP, endDrag, true);
        }

        private function drag(e:MouseEvent):void
        {
            if (dragging == SLIDER) {
                slideTo(e);
                return;
            }
            var x:Number = globalToLocal(new Point(e.stageX, e.stageY)).x;
            yaw += (x - lastX) * 0.008;
            lastX = x;
        }

        private function endDrag(e:MouseEvent):void { release(); }

        public function release():void
        {
            if (dragStage) {
                dragStage.removeEventListener(MouseEvent.MOUSE_MOVE, drag, true);
                dragStage.removeEventListener(MouseEvent.MOUSE_UP, endDrag, true);
                dragStage = null;
            }
            dragging = NOTHING;
            held = "";
            acceptHeld = false;
        }

        private function wheel(e:MouseEvent):void { zoomBy(e.delta); }

        private function zoomBy(steps:Number):void
        {
            zoom = Math.max(0.5, Math.min(2.5, zoom * Math.pow(1.08, steps)));
        }

        private function backClick(e:MouseEvent):void { close(); }

        private function close():void
        {
            release();
            closed();
        }

        public function userEvent(key:String, pressed:Boolean):Boolean
        {
            switch (key) {
                case "Up": case "Down": case "Left": case "Right": case "Accept": case "Cancel":
                case "LShoulder": case "RShoulder": case "XButton": case "YButton": case "PageUp": case "PageDown": break;
                default: return false;
            }
            if (!pressed) {
                if (key == held) held = "";
                if (key == "Accept") acceptHeld = false;
                if (key == "Cancel") close();
                return true;
            }
            if (key == held || key == "Cancel") return true;
            if (key == "Accept") {
                if (!acceptHeld && selected >= 0 && rows[selected].enabled) code.press(selected);
                acceptHeld = true;
                return true;
            }
            held = key;
            repeatAt = getTimer() + 340;
            step();
            return true;
        }

        private function step():void
        {
            switch (held) {
                case "Up": move(-1); break;
                case "Down": move(1); break;
                case "Left": case "Right": if (selected >= 0) code.step(selected, held == "Left" ? -1 : 1); break;
                case "LShoulder": yaw -= 0.1; break;
                case "RShoulder": yaw += 0.1; break;
                case "XButton": case "PageDown": zoomBy(-1); break;
                case "YButton": case "PageUp": zoomBy(1); break;
            }
        }

        public function advance():void
        {
            var now:int = getTimer();
            var seconds:Number = Math.min(0.05, (now - lastFrame) / 1000);
            lastFrame = now;
            if (held && now >= repeatAt) {
                step();
                repeatAt = now + 75;
            }

            var state:Object = code.update(yaw, zoom);
            if (!state) return;
            yaw += state.stickX * seconds * 2.4;
            zoomBy(state.stickY * seconds * 14);
            if (notice.text != state.notice) BodyMenuStyle.fit(notice, state.notice);
            if (showingPad !== state.gamepad) {
                showingPad = state.gamepad;
                BodyMenuStyle.setText(legend, state.gamepad
                    ? "Right stick to turn and zoom    •    D-pad to adjust    •    B to go back"
                    : "Drag to turn    •    Scroll to zoom    •    Arrow keys to adjust    •    Esc to go back");
            }
            if (state.rows) {
                var first:Boolean = !rows.length;
                rows = state.rows;
                layout();
                if (first) select(2);
                else if (!rows[selected].enabled) move(-1);
                paintAll();
            }

            if (state.ready != ready) {
                ready = state.ready;
                viewport.graphics.clear();
                // Nearly invisible, so the window still takes the mouse.
                box(viewport, 0, 0, VIEW_WIDTH, VIEW_HEIGHT, ready ? 0 : BodyMenuStyle.panel, ready ? 0.01 : 1);
                message.visible = !ready;
            }
            if (state.failed) {
                BodyMenuStyle.setText(message, "The preview isn't available right now. The sliders still work.");
            }
        }
    }
}
