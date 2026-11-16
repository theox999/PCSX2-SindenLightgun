using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text.Json;

namespace SindenLightgun
{
    // The native settings and camera preview share the same locale catalog.
    internal static class UiText
    {
        private static readonly string systemLanguage=CultureInfo.CurrentUICulture.Name;
        private static string language=systemLanguage;
        private static Dictionary<string,string> values;
        private static bool loaded;
        internal static void SetLanguage(string requested)
        {
            if(string.IsNullOrEmpty(requested))requested=systemLanguage;
            if(requested==language && loaded)return;
            language=requested;values=null;loaded=true;
            try
            {
                var all=JsonSerializer.Deserialize<Dictionary<string,Dictionary<string,string>>>(File.ReadAllText(Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"data","localization","sinden-ui.json")));
                all.TryGetValue(language,out values);
                if(values==null)foreach(var item in all)if(item.Key.Split('-')[0]==language.Split('-')[0]){values=item.Value;break;}
            }
            catch(IOException){}
            catch(JsonException){}
            try{CultureInfo.CurrentUICulture=CultureInfo.GetCultureInfo(language);}catch(CultureNotFoundException){}
        }
        internal static string T(string english)
        {
            if(!loaded)SetLanguage(language);
            return values!=null && values.TryGetValue(english,out string text)?text:english;
        }
        internal static string F(string english,params object[] args)
        {
            string text=T(english);
            for(int i=0;i<args.Length;i++)text=text.Replace("%"+(i+1),Convert.ToString(args[i],CultureInfo.CurrentUICulture));
            return text;
        }
    }
}
