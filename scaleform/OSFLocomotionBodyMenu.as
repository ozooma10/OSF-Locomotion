package
{
    import flash.display.MovieClip;
    import flash.display.Stage;
    import flash.display.StageScaleMode;
    import flash.events.Event;
    import flash.events.KeyboardEvent;
    import flash.ui.Keyboard;

    [SWF(width="1920", height="1080", frameRate="60", backgroundColor="#08151C")]
    public final class OSFLocomotionBodyMenu extends MovieClip
    {
        public var BGSCodeObj:Object = {};
        private var bridgeReady:Boolean;
        private var closing:Boolean;
        private var menuStage:Stage;
        private var panel:BodyMenuPanel;

        public function OSFLocomotionBodyMenu()
        {
            addEventListener(Event.ADDED_TO_STAGE, initialize);
            addEventListener(Event.REMOVED_FROM_STAGE, removed);
        }

        public function onCodeObjCreate():void
        {
            bridgeReady = true;
            initialize();
        }

        private function initialize(event:Event = null):void
        {
            if (!stage || !bridgeReady || menuStage || closing) return;
            try {
                menuStage = stage;
                menuStage.scaleMode = StageScaleMode.SHOW_ALL;
                menuStage.stageFocusRect = false;
                panel = new BodyMenuPanel(BGSCodeObj, close);
                addChild(panel);
                menuStage.addEventListener(KeyboardEvent.KEY_DOWN, keyboard, true, 50);
                menuStage.addEventListener(KeyboardEvent.KEY_UP, keyboard, true, 50);
                menuStage.addEventListener(Event.DEACTIVATE, deactivate);
                addEventListener(Event.ENTER_FRAME, advance);
            } catch (error:Error) {
                fail(error);
            }
        }

        private function advance(event:Event):void
        {
            if (!closing && panel) {
                try { panel.advance(); }
                catch (error:Error) { fail(error); }
            }
        }

        public function ProcessUserEvent(name:String, pressed:Boolean):Boolean
        {
            return panel && !closing && panel.userEvent(name, pressed);
        }

        private function keyboard(event:KeyboardEvent):void
        {
            var name:String;
            switch (event.keyCode) {
                case Keyboard.UP: name = "Up"; break;
                case Keyboard.DOWN: name = "Down"; break;
                case Keyboard.LEFT: name = "Left"; break;
                case Keyboard.RIGHT: name = "Right"; break;
                case Keyboard.PAGE_UP: name = "PageUp"; break;
                case Keyboard.PAGE_DOWN: name = "PageDown"; break;
                case Keyboard.ENTER: name = "Accept"; break;
                case Keyboard.ESCAPE:
                case Keyboard.TAB: name = "Cancel"; break;
                case 219: name = "LShoulder"; break;
                case 221: name = "RShoulder"; break;
                default: return;
            }
            event.stopImmediatePropagation();
            event.preventDefault();
            ProcessUserEvent(name, event.type == KeyboardEvent.KEY_DOWN);
        }

        private function deactivate(event:Event):void
        {
            if (panel) panel.release();
        }

        private function fail(error:Error):void
        {
            closing = true;
            BGSCodeObj.close(error.toString());
        }

        private function close():void
        {
            if (closing) return;
            closing = true;
            BGSCodeObj.close();
        }

        private function removed(event:Event):void
        {
            if (event.target != this || !menuStage) return;
            removeEventListener(Event.ENTER_FRAME, advance);
            menuStage.removeEventListener(KeyboardEvent.KEY_DOWN, keyboard, true);
            menuStage.removeEventListener(KeyboardEvent.KEY_UP, keyboard, true);
            menuStage.removeEventListener(Event.DEACTIVATE, deactivate);
            if (panel) panel.release();
            menuStage = null;
        }
    }
}
