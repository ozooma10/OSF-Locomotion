package
{
    import flash.display.MovieClip;
    import flash.text.TextField;
    import flash.text.TextFormat;

    public final class BodyMenuStyle
    {
        public static const TITLE_SIZE:Number = CONFIG::largeText ? 38 : 34;
        public static const BODY_SIZE:Number = CONFIG::largeText ? 22 : 19;
        public static const SMALL_SIZE:Number = CONFIG::largeText ? 18 : 15;

        public static const ink:uint = 0x08151C;
        public static const text:uint = 0xF1F2EC;
        public static const muted:uint = 0xAABCC6;
        public static const selectionFill:uint = text;
        public static const selectionText:uint = ink;
        public static const row:uint = 0x24363F;
        public static const panel:uint = 0x0E1B23;
        public static const track:uint = 0x40545F;
        public static const line:uint = 0x52646D;
        public static const accent:uint = 0xDE9D65;

        public static function field(text:String, x:Number, y:Number, width:Number, height:Number,
                                     size:Number, color:uint):TextField
        {
            var symbol:MovieClip = new BodyMenuTextField();
            var result:TextField = symbol.getChildAt(0) as TextField;
            symbol.removeChild(result);
            var format:TextFormat = new TextFormat();
            format.size = size;
            format.color = color;
            result.defaultTextFormat = format;
            result.textColor = color;
            setText(result, text);
            result.x = x;
            result.y = y;
            result.width = width;
            result.height = height;
            result.selectable = false;
            result.mouseEnabled = false;
            return result;
        }

        public static function setText(field:TextField, text:String):void
        {
            var format:TextFormat = field.defaultTextFormat;
            format.color = field.textColor;
            field.text = text;
            field.defaultTextFormat = format;
            field.setTextFormat(format);
        }

        public static function align(field:TextField, alignment:String):void
        {
            var format:TextFormat = field.defaultTextFormat;
            format.align = alignment;
            field.defaultTextFormat = format;
            field.setTextFormat(format);
        }

        // Shortens one line of text to the field.
        public static function fit(field:TextField, text:String):void
        {
            setText(field, text);
            var end:int = text.length;
            while (end > 0 && field.textWidth > field.width - 6) setText(field, text.substr(0, --end) + "...");
        }
    }
}
