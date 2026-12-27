using MuMech;

namespace MechJebTweaks
{
    /// <summary>
    /// A number field of MechJeb that takes a comma for a point. MechJeb's own fields keep it, and the game's culture reads «88,5» as 885 (a comma parts the thousands there): an
    /// entry orbit of 885 km, a heat limit of 875 %.
    /// </summary>
    internal sealed class CommaField : IEditable
    {
        private readonly IEditable _field;

        public CommaField(IEditable field)
        {
            _field = field;
        }

        public string Text
        {
            get => _field.Text;
            set => _field.Text = value?.Replace(',', '.');
        }
    }

    internal static class Fields
    {
        /// <summary>The field as our windows show it.</summary>
        public static IEditable Typed(this IEditable field) => new CommaField(field);
    }
}
