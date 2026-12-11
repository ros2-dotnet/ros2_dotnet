/* Copyright 2026 Stefan Hoffmann <stefan.hoffmann@4am-robotics.com>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Globalization;
using System.Linq;
using rcl_interfaces.msg;

namespace ROS2
{
    public enum ParameterKind
    {
        NotSet = ParameterType.PARAMETER_NOT_SET,
        Bool = ParameterType.PARAMETER_BOOL,
        Integer = ParameterType.PARAMETER_INTEGER,
        Double = ParameterType.PARAMETER_DOUBLE,
        String = ParameterType.PARAMETER_STRING,
        ByteArray = ParameterType.PARAMETER_BYTE_ARRAY,
        BoolArray = ParameterType.PARAMETER_BOOL_ARRAY,
        IntegerArray = ParameterType.PARAMETER_INTEGER_ARRAY,
        DoubleArray = ParameterType.PARAMETER_DOUBLE_ARRAY,
        StringArray = ParameterType.PARAMETER_STRING_ARRAY
    }

    /// <summary>
    /// Immutable name and value of a parameter.
    /// Array values are copied on creation and exposed as read-only lists.
    /// Two instances are equal if name, kind and value are equal, array values
    /// are compared element-wise.
    /// </summary>
    public sealed class ParameterRecord : IEquatable<ParameterRecord>
    {
        // Either bool, long, double, string or a ReadOnlyCollection<T> of
        // byte, bool, long, double or string. null for ParameterKind.NotSet.
        private readonly object _value;

        // Only provide public Create methods.
        // This allows to introduce ParameterRecord<T> later on if needed.
        // Constructors can't return subtypes, but create methods can.
        private ParameterRecord(string name, ParameterKind kind, object value)
        {
            Name = name ?? throw new ArgumentNullException(nameof(name));
            Kind = kind;
            if (value == null && kind != ParameterKind.NotSet)
            {
                throw new ArgumentNullException(nameof(value));
            }

            _value = value;
        }

        public string Name { get; }
        public ParameterKind Kind { get; }

        public static ParameterRecord Create(string name, bool value)
            => new ParameterRecord(name, ParameterKind.Bool, value);

        public static ParameterRecord Create(string name, long value)
            => new ParameterRecord(name, ParameterKind.Integer, value);

        public static ParameterRecord Create(string name, double value)
            => new ParameterRecord(name, ParameterKind.Double, value);

        public static ParameterRecord Create(string name, string value)
            => new ParameterRecord(name, ParameterKind.String, value);

        public static ParameterRecord Create(string name, IEnumerable<byte> value)
            => new ParameterRecord(name, ParameterKind.ByteArray, CopyToReadOnly(value));

        public static ParameterRecord Create(string name, IEnumerable<bool> value)
            => new ParameterRecord(name, ParameterKind.BoolArray, CopyToReadOnly(value));

        public static ParameterRecord Create(string name, IEnumerable<long> value)
            => new ParameterRecord(name, ParameterKind.IntegerArray, CopyToReadOnly(value));

        public static ParameterRecord Create(string name, IEnumerable<double> value)
            => new ParameterRecord(name, ParameterKind.DoubleArray, CopyToReadOnly(value));

        public static ParameterRecord Create(string name, IEnumerable<string> value)
        {
            // null elements can't be converted to a message.
            ReadOnlyCollection<string> values = CopyToReadOnly(value);
            if (values.Contains(null)) throw new ArgumentException("The values must not contain null.", nameof(value));

            return new ParameterRecord(name, ParameterKind.StringArray, values);
        }

        /// <summary>
        /// Creates a <see cref="ParameterRecord"/> without a value.
        /// All getters throw and all TryGet methods return false for it.
        /// Setting a parameter to a value of kind <see cref="ParameterKind.NotSet"/> is not supported.
        /// </summary>
        public static ParameterRecord CreateNotSet(string name)
            => new ParameterRecord(name, ParameterKind.NotSet, null);

        /// <summary>
        /// Creates a <see cref="ParameterRecord"/> from a message. All values are copied.
        /// </summary>
        public static ParameterRecord CreateFromMessage(Parameter msg)
        {
            if (msg == null) throw new ArgumentNullException(nameof(msg));

            switch (msg.Value.Type)
            {
                case ParameterType.PARAMETER_NOT_SET:
                    return CreateNotSet(msg.Name);
                case ParameterType.PARAMETER_BOOL:
                    return Create(msg.Name, msg.Value.BoolValue);
                case ParameterType.PARAMETER_INTEGER:
                    return Create(msg.Name, msg.Value.IntegerValue);
                case ParameterType.PARAMETER_DOUBLE:
                    return Create(msg.Name, msg.Value.DoubleValue);
                case ParameterType.PARAMETER_STRING:
                    return Create(msg.Name, msg.Value.StringValue);
                case ParameterType.PARAMETER_BYTE_ARRAY:
                    return Create(msg.Name, msg.Value.ByteArrayValue);
                case ParameterType.PARAMETER_BOOL_ARRAY:
                    return Create(msg.Name, msg.Value.BoolArrayValue);
                case ParameterType.PARAMETER_INTEGER_ARRAY:
                    return Create(msg.Name, msg.Value.IntegerArrayValue);
                case ParameterType.PARAMETER_DOUBLE_ARRAY:
                    return Create(msg.Name, msg.Value.DoubleArrayValue);
                case ParameterType.PARAMETER_STRING_ARRAY:
                    return Create(msg.Name, msg.Value.StringArrayValue);
                default:
                    throw new InvalidParameterTypeException(msg.Name, $"Type code {msg.Value.Type} is not a valid parameter type!");
            }
        }

        private static ReadOnlyCollection<T> CopyToReadOnly<T>(IEnumerable<T> value)
        {
            if (value == null) throw new ArgumentNullException(nameof(value));

            return value.ToList().AsReadOnly();
        }

        // Get<T>() and TryGet<T>() are private on purpose, don't make them public:
        // T has to match the internal storage type exactly (e.g.
        // IReadOnlyList<long>, not List<long>, long[] or int), otherwise the
        // call compiles but fails at runtime. The typed getters below cover all
        // parameter kinds without this pitfall.
        private T Get<T>()
        {
            if (_value is T value)
            {
                return value;
            }

            throw new InvalidCastException($"Parameter value is not of type {typeof(T).Name}");
        }

        private bool TryGet<T>(out T value)
        {
            if (_value is T castValue)
            {
                value = castValue;
                return true;
            }

            value = default;
            return false;
        }

        // The Get methods throw an InvalidCastException if the value is of a
        // different kind, the TryGet methods return false in this case.

        public bool GetBool() => Get<bool>();
        public bool TryGetBool(out bool value) => TryGet(out value);

        public long GetInteger() => Get<long>();
        public bool TryGetInteger(out long value) => TryGet(out value);

        public double GetDouble() => Get<double>();
        public bool TryGetDouble(out double value) => TryGet(out value);

        public string GetString() => Get<string>();
        public bool TryGetString(out string value) => TryGet(out value);

        public IReadOnlyList<byte> GetByteArray() => Get<IReadOnlyList<byte>>();
        public bool TryGetByteArray(out IReadOnlyList<byte> value) => TryGet(out value);

        public IReadOnlyList<bool> GetBoolArray() => Get<IReadOnlyList<bool>>();
        public bool TryGetBoolArray(out IReadOnlyList<bool> value) => TryGet(out value);

        public IReadOnlyList<long> GetIntegerArray() => Get<IReadOnlyList<long>>();
        public bool TryGetIntegerArray(out IReadOnlyList<long> value) => TryGet(out value);

        public IReadOnlyList<double> GetDoubleArray() => Get<IReadOnlyList<double>>();
        public bool TryGetDoubleArray(out IReadOnlyList<double> value) => TryGet(out value);

        public IReadOnlyList<string> GetStringArray() => Get<IReadOnlyList<string>>();
        public bool TryGetStringArray(out IReadOnlyList<string> value) => TryGet(out value);

        /// <summary>
        /// Creates a message from this <see cref="ParameterRecord"/>. All values are copied.
        /// </summary>
        public Parameter ToMessage()
        {
            Parameter msg = new Parameter
            {
                Name = Name,
                Value = new ParameterValue { Type = (byte)Kind }
            };

            switch (Kind)
            {
                case ParameterKind.NotSet:
                    break;
                case ParameterKind.Bool:
                    msg.Value.BoolValue = (bool)_value;
                    break;
                case ParameterKind.Integer:
                    msg.Value.IntegerValue = (long)_value;
                    break;
                case ParameterKind.Double:
                    msg.Value.DoubleValue = (double)_value;
                    break;
                case ParameterKind.String:
                    msg.Value.StringValue = (string)_value;
                    break;
                case ParameterKind.ByteArray:
                    msg.Value.ByteArrayValue.AddRange((IReadOnlyList<byte>)_value);
                    break;
                case ParameterKind.BoolArray:
                    msg.Value.BoolArrayValue.AddRange((IReadOnlyList<bool>)_value);
                    break;
                case ParameterKind.IntegerArray:
                    msg.Value.IntegerArrayValue.AddRange((IReadOnlyList<long>)_value);
                    break;
                case ParameterKind.DoubleArray:
                    msg.Value.DoubleArrayValue.AddRange((IReadOnlyList<double>)_value);
                    break;
                case ParameterKind.StringArray:
                    msg.Value.StringArrayValue.AddRange((IReadOnlyList<string>)_value);
                    break;
                default:
                    // Can't happen as no other types are passed to the private constructor.
                    throw new InvalidParameterTypeException(Name, $"Type code {(byte)Kind} is not a valid parameter type!");
            }

            return msg;
        }

        public bool Equals(ParameterRecord other)
        {
            if (other is null) return false;
            if (ReferenceEquals(this, other)) return true;

            if (Kind != other.Kind) return false;
            if (!string.Equals(Name, other.Name, StringComparison.Ordinal)) return false;

            switch (Kind)
            {
                case ParameterKind.NotSet:
                    return true;
                case ParameterKind.ByteArray:
                    return SequenceEqual<byte>(other);
                case ParameterKind.BoolArray:
                    return SequenceEqual<bool>(other);
                case ParameterKind.IntegerArray:
                    return SequenceEqual<long>(other);
                case ParameterKind.DoubleArray:
                    return SequenceEqual<double>(other);
                case ParameterKind.StringArray:
                    return SequenceEqual<string>(other);
                default:
                    // bool, long, double and string. double.Equals treats NaN
                    // as equal to NaN, which is consistent with GetHashCode.
                    return _value.Equals(other._value);
            }
        }

        public override bool Equals(object obj) => Equals(obj as ParameterRecord);

        public override int GetHashCode()
        {
            // System.HashCode is not available in netstandard2.0.
            unchecked
            {
                int hash = 17;
                hash = hash * 31 + StringComparer.Ordinal.GetHashCode(Name);
                hash = hash * 31 + (int)Kind;
                hash = hash * 31 + GetValueHashCode();
                return hash;
            }
        }

        public static bool operator ==(ParameterRecord left, ParameterRecord right)
        {
            if (left is null) return right is null;
            return left.Equals(right);
        }

        public static bool operator !=(ParameterRecord left, ParameterRecord right) => !(left == right);

        public override string ToString() => $"{Name} ({Kind}): {FormatValue()}";

        private bool SequenceEqual<T>(ParameterRecord other)
            => ((IReadOnlyList<T>)_value).SequenceEqual((IReadOnlyList<T>)other._value);

        private int GetValueHashCode()
        {
            switch (Kind)
            {
                case ParameterKind.NotSet:
                    return 0;
                case ParameterKind.ByteArray:
                    return GetSequenceHashCode<byte>();
                case ParameterKind.BoolArray:
                    return GetSequenceHashCode<bool>();
                case ParameterKind.IntegerArray:
                    return GetSequenceHashCode<long>();
                case ParameterKind.DoubleArray:
                    return GetSequenceHashCode<double>();
                case ParameterKind.StringArray:
                    return GetSequenceHashCode<string>();
                default:
                    return _value.GetHashCode();
            }
        }

        private int GetSequenceHashCode<T>()
        {
            var values = (IReadOnlyList<T>)_value;
            var comparer = EqualityComparer<T>.Default;
            unchecked
            {
                int hash = values.Count;
                foreach (T value in values)
                {
                    hash = hash * 31 + comparer.GetHashCode(value);
                }

                return hash;
            }
        }

        private string FormatValue()
        {
            switch (Kind)
            {
                case ParameterKind.NotSet:
                    return "not set";
                case ParameterKind.String:
                    return $"\"{_value}\"";
                case ParameterKind.ByteArray:
                    return FormatSequence<byte>();
                case ParameterKind.BoolArray:
                    return FormatSequence<bool>();
                case ParameterKind.IntegerArray:
                    return FormatSequence<long>();
                case ParameterKind.DoubleArray:
                    return FormatSequence<double>();
                case ParameterKind.StringArray:
                    return "[" + string.Join(", ", ((IReadOnlyList<string>)_value).Select(value => $"\"{value}\"")) + "]";
                default:
                    return FormatScalar(_value);
            }
        }

        private string FormatSequence<T>()
            => "[" + string.Join(", ", ((IReadOnlyList<T>)_value).Select(value => FormatScalar(value))) + "]";

        private static string FormatScalar(object value)
            => value is IFormattable formattable
                ? formattable.ToString(null, CultureInfo.InvariantCulture)
                : value.ToString();
    }
}
