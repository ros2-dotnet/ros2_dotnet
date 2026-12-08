/* Copyright 2023 Queensland University of Technology.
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
using System.Linq;
using System.Runtime.InteropServices;
using rcl_interfaces.msg;
using rcl_interfaces.srv;
using ROS2.ParameterHandling;

namespace ROS2
{
    internal class ParameterHandler
    {
        private readonly Node _node;
        private readonly IDictionary<string, Parameter> _parameters = new Dictionary<string, Parameter>();
        private readonly IDictionary<string, ParameterDescriptor> _descriptors = new Dictionary<string, ParameterDescriptor>();

        private readonly Publisher<ParameterEvent> _publisherEvent;

        private Action<IReadOnlyList<ParameterRecord>> _postSetParametersCallbacks;

        internal ParameterHandler(Node node)
        {
            _node = node;
            _publisherEvent = node.CreatePublisher<ParameterEvent>("/parameter_events", QosProfile.ParameterEventsProfile);

            // TODO: (sh) Use QosProfile.ParametersProfile for the services like
            // rclcpp and rclpy, once CreateService accepts a QoS profile.
            node.CreateService<DescribeParameters, DescribeParameters_Request, DescribeParameters_Response>("~/describe_parameters", OnDescribeParametersServiceRequest);
            node.CreateService<GetParameterTypes, GetParameterTypes_Request, GetParameterTypes_Response>("~/get_parameter_types", OnGetParameterTypesServiceRequest);
            node.CreateService<GetParameters, GetParameters_Request, GetParameters_Response>("~/get_parameters", OnGetParametersServiceRequest);
            node.CreateService<ListParameters, ListParameters_Request, ListParameters_Response>("~/list_parameters", OnListParametersServiceRequest);
            node.CreateService<SetParameters, SetParameters_Request, SetParameters_Response>("~/set_parameters", OnSetParametersServiceRequest);
            node.CreateService<SetParametersAtomically, SetParametersAtomically_Request, SetParametersAtomically_Response>("~/set_parameters_atomically", OnSetParametersAtomicallyServiceRequest);
        }

        #region Service Request Handlers

        private void OnDescribeParametersServiceRequest(DescribeParameters_Request request, DescribeParameters_Response response)
        {
            foreach (string name in request.Names)
            {
                if (_descriptors.TryGetValue(name, out ParameterDescriptor descriptor))
                {
                    response.Descriptors.Add(descriptor);
                }
                else
                {
                    // return an empty list if one parameter is not declared.
                    response.Descriptors.Clear();
                    return;
                }
            }
        }

        private void OnGetParameterTypesServiceRequest(GetParameterTypes_Request request, GetParameterTypes_Response response)
        {
            foreach (string name in request.Names)
            {
                if (_parameters.TryGetValue(name, out Parameter parameter))
                {
                    response.Types.Add(parameter.Value.Type);
                }
                else
                {
                    // return an empty list if one parameter is not declared.
                    response.Types.Clear();
                    return;
                }
            }
        }

        private void OnGetParametersServiceRequest(GetParameters_Request request, GetParameters_Response response)
        {
            foreach (string parameterName in request.Names)
            {
                if (_parameters.TryGetValue(parameterName, out Parameter parameter))
                {
                    response.Values.Add(parameter.Value);
                }
                else
                {
                    // return an empty list if one parameter is not declared.
                    response.Values.Clear();
                    return;
                }
            }
        }

        private void OnListParametersServiceRequest(ListParameters_Request request, ListParameters_Response response)
        {
            try
            {
                if (request.Depth >= 0 && request.Depth <= int.MaxValue)
                {
                    response.Result = ListParameters(request.Prefixes, (int)request.Depth);
                }
                else
                {
                    // return an empty list if the depth is too large.
                }
            }
            catch (Exception)
            {
                response.Result.Names.Clear();
                response.Result.Prefixes.Clear();
            }
        }

        private void OnSetParametersServiceRequest(SetParameters_Request request, SetParameters_Response response)
        {
            foreach (Parameter source in request.Parameters)
            {
                SetParametersResult result = SetParametersAtomicallyFromService(new List<Parameter> { source });
                response.Results.Add(result);
            }
        }

        private void OnSetParametersAtomicallyServiceRequest(SetParametersAtomically_Request request, SetParametersAtomically_Response response)
        {
            response.Result = SetParametersAtomicallyFromService(request.Parameters);
        }

        private SetParametersResult SetParametersAtomicallyFromService(List<Parameter> parameters)
        {
            SetParametersResult result;
            try
            {
                result = ApplyParametersAtomically(parameters);
            }
            catch (Exception ex)
            {
                return new SetParametersResult
                {
                    Successful = false,
                    Reason = ex.Message
                };
            }

            if (result.Successful)
            {
                try
                {
                    InvokePostSetParametersCallbacks(parameters);
                }
                catch (Exception)
                {
                    // TODO: (sh) Add logging. The parameters are already set at
                    // this point, so don't report a failure to the caller.
                }
            }

            return result;
        }

        #endregion

        public IDisposable AddPostSetParametersCallback(Action<IReadOnlyList<ParameterRecord>> callback)
        {
            var disposable = new PostSetParametersDisposable(this, callback);
            _postSetParametersCallbacks += callback;
            return disposable;
        }

        internal void RemovePostSetParametersCallback(Action<IReadOnlyList<ParameterRecord>> callback)
        {
            _postSetParametersCallbacks -= callback;
        }

        private ParameterEvent GenerateParameterEventMessage()
        {
            return new ParameterEvent
            {
                Node = _node.FullyQualifiedName,
                Stamp = _node.Clock.Now()
            };
        }

        private void PublishParametersDeclaredEvent(List<Parameter> parameters)
        {
            ParameterEvent parameterEvent = GenerateParameterEventMessage();
            parameterEvent.NewParameters.AddRange(parameters);
            _publisherEvent.Publish(parameterEvent);
        }

        private void PublishParametersChangedEvent(IEnumerable<Parameter> parameters)
        {
            ParameterEvent parameterEvent = GenerateParameterEventMessage();
            parameterEvent.ChangedParameters.AddRange(parameters);
            _publisherEvent.Publish(parameterEvent);
        }

        private void PublishParametersDeletedEvent(IEnumerable<Parameter> parameters)
        {
            ParameterEvent parameterEvent = GenerateParameterEventMessage();
            parameterEvent.DeletedParameters.AddRange(parameters);
            _publisherEvent.Publish(parameterEvent);
        }

        private bool TryGetParameterOverride(string name, ParameterValue parameterOverride)
        {
            if (!RCLdotnet.HasGlobalParameterOverrides) return false;

            ParameterDelegates.LookupResult lookupResult;

            using (SafeHandle messageHandle = MessageStaticMemberCache<ParameterValue>.CreateMessageHandle())
            {
                RCLdotnet.WriteToMessageHandle(parameterOverride, messageHandle);
                lookupResult = (ParameterDelegates.LookupResult)ParameterDelegates.native_rcl_try_get_parameter(messageHandle, RCLdotnet.GlobalParameterOverrideHandle, _node.Handle, name);
                if (lookupResult == ParameterDelegates.LookupResult.Found)
                {
                    // Only read from the message handle if the parameter is
                    // overridden, as the value is not valid otherwise.
                    RCLdotnet.ReadFromMessageHandle(parameterOverride, messageHandle);
                }
            }

            switch (lookupResult)
            {
                case ParameterDelegates.LookupResult.Found:
                    return true;
                case ParameterDelegates.LookupResult.TypeMismatch:
                    throw new InvalidParameterTypeException(name, $"The override for parameter \"{name}\" doesn't match the declared type {(ParameterKind)parameterOverride.Type}!");
                default:
                    return false;
            }
        }

        private ParameterRecord DeclareParameter(string name, byte typeCode, Action<ParameterValue> assignDefaultCallback, ParameterDescriptor descriptor = null)
        {
            // rclcpp and rclpy reject empty names as well. The other naming
            // rules (allowed characters, separators) are not validated yet.
            if (name == null) throw new ArgumentNullException(nameof(name));
            if (name.Length == 0) throw new ArgumentException("The parameter name must not be empty.", nameof(name));

            if (descriptor == null)
            {
                descriptor = new ParameterDescriptor
                {
                    Name = name,
                    Type = typeCode
                };
            }
            else
            {
                // Copy the descriptor to avoid mutation of the internal storage via mutable object.
                descriptor = RCLdotnet.DeepCopyMessage(descriptor);

                // Override the name and type in the provided descriptor.
                // rclpy and rclcpp do this in here:
                // - https://github.com/ros2/rclpy/blob/4e8b071127228d5dace5aebf61d02260ecb91253/rclpy/rclpy/node.py#L1303
                // - https://github.com/ros2/rclcpp/blob/a0a2a067d84fd6a38ab4f71b691d51ca5aa97ba5/rclcpp/src/rclcpp/node_interfaces/node_parameters.cpp#L460
                // - https://github.com/ros2/rclcpp/blob/a0a2a067d84fd6a38ab4f71b691d51ca5aa97ba5/rclcpp/src/rclcpp/node_interfaces/node_parameters.cpp#L287-L289
                descriptor.Name = name;
                descriptor.Type = typeCode;
            }

            // This check doesn't happen atomically, but so is it in rclcpp and
            // rclpy as far as I can see as well. Maybe check if this should be
            // changed (upstream as well).
            if (_parameters.TryGetValue(name, out Parameter parameter))
            {
                throw new ParameterAlreadyDeclaredException(name);
            }

            ParameterValue declaredValue = new ParameterValue { Type = typeCode };
            Parameter declaredParameter = new Parameter { Name = name, Value = declaredValue };
            if (!TryGetParameterOverride(name, declaredValue))
            {
                // The callback assures the provided value is copied to avoid
                // mutation of the internal parameter values via mutable
                // objects.
                assignDefaultCallback?.Invoke(declaredParameter.Value);
            }

            _parameters.Add(name, declaredParameter);
            _descriptors.Add(name, descriptor);

            PublishParametersDeclaredEvent(new List<Parameter> { declaredParameter });

            // Copy into local variable to avoid races when another thread deregisters the last callback.
            var postSetParametersCallbacks = _postSetParametersCallbacks;
            if (postSetParametersCallbacks != null)
            {
                IReadOnlyList<ParameterRecord> parameterObjects = new List<ParameterRecord> { ParameterRecord.CreateFromMessage(declaredParameter) }.AsReadOnly();
                postSetParametersCallbacks.Invoke(parameterObjects);
            }

            return ParameterRecord.CreateFromMessage(declaredParameter);
        }

        public ParameterRecord DeclareParameter(string name, bool defaultValue, ParameterDescriptor descriptor = null)
        {
            return DeclareParameter(name, ParameterType.PARAMETER_BOOL, value => { value.BoolValue = defaultValue; }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, long defaultValue, ParameterDescriptor descriptor = null)
        {
            return DeclareParameter(name, ParameterType.PARAMETER_INTEGER, value => { value.IntegerValue = defaultValue; }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, double defaultValue, ParameterDescriptor descriptor = null)
        {
            return DeclareParameter(name, ParameterType.PARAMETER_DOUBLE, value => { value.DoubleValue = defaultValue; }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, string defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterType.PARAMETER_STRING, value => { value.StringValue = defaultValue; }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<byte> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterType.PARAMETER_BYTE_ARRAY, value =>
            {
                value.ByteArrayValue.AddRange(defaultValue);
            }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<bool> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterType.PARAMETER_BOOL_ARRAY, value =>
            {
                value.BoolArrayValue.AddRange(defaultValue);
            }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<long> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterType.PARAMETER_INTEGER_ARRAY, value =>
            {
                value.IntegerArrayValue.AddRange(defaultValue);
            }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<double> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterType.PARAMETER_DOUBLE_ARRAY, value =>
            {
                value.DoubleArrayValue.AddRange(defaultValue);
            }, descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<string> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            // null elements can't be converted to a message.
            List<string> values = defaultValue.ToList();
            if (values.Contains(null)) throw new ArgumentException("The default value must not contain null.", nameof(defaultValue));

            return DeclareParameter(name, ParameterType.PARAMETER_STRING_ARRAY, value =>
            {
                value.StringArrayValue.AddRange(values);
            }, descriptor);
        }

        public void UndeclareParameter(string name)
        {
            if (!_descriptors.TryGetValue(name, out ParameterDescriptor descriptor))
            {
                throw new ParameterNotDeclaredException(name);
            }

            if (descriptor.ReadOnly) throw new ParameterImmutableException(name);

            Parameter parameter = _parameters[name];

            _parameters.Remove(name);
            _descriptors.Remove(name);

            // rclcpp and rclpy don't publish an event when undeclaring a
            // parameter. Publish it anyway, as this is what the
            // deleted_parameters field is meant for, and it keeps tools
            // listening to /parameter_events in sync.
            PublishParametersDeletedEvent(new List<Parameter> { parameter });
        }

        public ParameterRecord GetParameter(string name)
        {
            if (_parameters.TryGetValue(name, out Parameter parameter))
            {
                // Do a deep copy the parameter here to avoid mutation of the
                // internal parameter values by the caller.
                return ParameterRecord.CreateFromMessage(parameter);
            }

            throw new ParameterNotDeclaredException(name);
        }

        public IReadOnlyList<ParameterRecord> GetParameters(IEnumerable<string> names)
        {
            if (names == null) throw new ArgumentNullException(nameof(names));

            List<ParameterRecord> results = new List<ParameterRecord>();

            foreach (string parameterName in names)
            {
                if (_parameters.TryGetValue(parameterName, out Parameter parameter))
                {
                    // Do a deep copy the parameter here to avoid mutation of the
                    // internal parameter values by the caller.
                    results.Add(ParameterRecord.CreateFromMessage(parameter));
                }
                else
                {
                    throw new ParameterNotDeclaredException(parameterName);
                }
            }

            return results;
        }

        public SetParametersResult SetParameter(ParameterRecord parameter)
        {
            if (parameter == null) throw new ArgumentNullException(nameof(parameter));

            // Do a deep copy the parameter here to avoid mutation of the
            // internal parameter values by the caller.
            var convertedParameters = new List<Parameter> { parameter.ToMessage() };
            return SetParametersAtomically(convertedParameters);
        }

        public IReadOnlyList<SetParametersResult> SetParameters(IEnumerable<ParameterRecord> parameters)
        {
            if (parameters == null) throw new ArgumentNullException(nameof(parameters));

            List<SetParametersResult> results = new List<SetParametersResult>();

            foreach (ParameterRecord source in parameters)
            {
                // Do a deep copy the parameter here to avoid mutation of the
                // internal parameter values by the caller.
                var convertedParameters = new List<Parameter> { source.ToMessage() };
                results.Add(SetParametersAtomically(convertedParameters));
            }

            return results;
        }

        public SetParametersResult SetParametersAtomically(IEnumerable<ParameterRecord> parameters)
        {
            if (parameters == null) throw new ArgumentNullException(nameof(parameters));

            // Do a deep copy the parameter here to avoid mutation of the
            // internal parameter values by the caller.
            var convertedParameters = parameters
                .Select(parameter => parameter.ToMessage())
                .ToList();

            return SetParametersAtomically(convertedParameters);
        }

        private SetParametersResult CheckParameterCompatibility(Parameter update)
        {
            SetParametersResult result = new SetParametersResult();
            if (!_descriptors.TryGetValue(update.Name, out ParameterDescriptor descriptor))
            {
                throw new ParameterNotDeclaredException(update.Name);
            }
            else if (descriptor.ReadOnly)
            {
                result.Successful = false;
                result.Reason = $"Parameter \"{update.Name}\" cannot be set because it is read-only!";
            }
            else if (update.Value.Type == ParameterType.PARAMETER_NOT_SET)
            {
                // rclcpp (Foxy) undeclares parameters set to NOT_SET. Since
                // Galactic this is only allowed for dynamically typed
                // parameters, which are not supported yet.
                result.Successful = false;
                result.Reason = $"Cannot undeclare statically typed parameter \"{update.Name}\" by setting it to NOT_SET!";
            }
            else if (update.Value.Type != descriptor.Type)
            {
                result.Successful = false;
                result.Reason = $"Wrong parameter type, parameter \"{update.Name}\" is of type {(ParameterKind)descriptor.Type}, setting it to {(ParameterKind)update.Value.Type} is not allowed!";
            }
            // TODO: Check value compatibility against ParameterDescriptor constraints.
            else
            {
                result.Successful = true;
            }

            return result;
        }

        private void UpdateParameter(Parameter source)
        {
            Parameter target = _parameters[source.Name];

            // The lists are already deep copied in the public methods.
            switch (source.Value.Type)
            {
                case ParameterType.PARAMETER_BOOL:
                    target.Value.BoolValue = source.Value.BoolValue;
                    break;
                case ParameterType.PARAMETER_INTEGER:
                    target.Value.IntegerValue = source.Value.IntegerValue;
                    break;
                case ParameterType.PARAMETER_DOUBLE:
                    target.Value.DoubleValue = source.Value.DoubleValue;
                    break;
                case ParameterType.PARAMETER_STRING:
                    target.Value.StringValue = source.Value.StringValue;
                    break;
                case ParameterType.PARAMETER_BYTE_ARRAY:
                    target.Value.ByteArrayValue = source.Value.ByteArrayValue;
                    break;
                case ParameterType.PARAMETER_BOOL_ARRAY:
                    target.Value.BoolArrayValue = source.Value.BoolArrayValue;
                    break;
                case ParameterType.PARAMETER_INTEGER_ARRAY:
                    target.Value.IntegerArrayValue = source.Value.IntegerArrayValue;
                    break;
                case ParameterType.PARAMETER_DOUBLE_ARRAY:
                    target.Value.DoubleArrayValue = source.Value.DoubleArrayValue;
                    break;
                case ParameterType.PARAMETER_STRING_ARRAY:
                    target.Value.StringArrayValue = source.Value.StringArrayValue;
                    break;
                default:
                    throw new InvalidParameterTypeException(source.Name, $"Type code {source.Value.Type} is not a valid parameter type!");
            }
        }

        private SetParametersResult SetParametersAtomically(List<Parameter> parameters)
        {
            SetParametersResult result = ApplyParametersAtomically(parameters);
            if (result.Successful)
            {
                InvokePostSetParametersCallbacks(parameters);
            }

            return result;
        }

        private SetParametersResult ApplyParametersAtomically(List<Parameter> parameters)
        {
            // Nothing to do, avoid publishing an empty event.
            if (parameters.Count == 0)
            {
                return new SetParametersResult { Successful = true };
            }

            SetParametersResult result = new SetParametersResult();

            foreach (Parameter source in parameters)
            {
                result = CheckParameterCompatibility(source);
                if (!result.Successful) break;
            }

            if (!result.Successful) return result;

            foreach (Parameter source in parameters)
            {
                UpdateParameter(source);
            }

            PublishParametersChangedEvent(parameters);

            return result;
        }

        private void InvokePostSetParametersCallbacks(List<Parameter> parameters)
        {
            if (parameters.Count == 0) return;

            // Copy into local variable to avoid races when another thread deregisters the last callback.
            var postSetParametersCallbacks = _postSetParametersCallbacks;
            if (postSetParametersCallbacks == null) return;

            // Do a deep copy the parameters here to avoid mutation of the
            // internal values by the callback.
            IReadOnlyList<ParameterRecord> parameterObjects = parameters
                .Select(message => ParameterRecord.CreateFromMessage(message))
                .ToList()
                .AsReadOnly();

            postSetParametersCallbacks.Invoke(parameterObjects);
        }

        public bool HasParameter(string name) => _parameters.ContainsKey(name);

        public ListParametersResult ListParameters(IEnumerable<string> prefixes, int depth)
        {
            if (prefixes == null) throw new ArgumentNullException(nameof(prefixes));

            List<string> prefixList = prefixes.ToList();

            if (depth < 0)
            {
                throw new ArgumentOutOfRangeException(nameof(depth), "Depth must be greater than or equal to 0.");
            }

            const char Separator = '.';
            bool SeparatorsLessThanDepth(string str) => str.Count(c => c == Separator) < depth;

            bool recursive = (prefixList.Count == 0) && (ulong)depth == ListParameters_Request.DEPTH_RECURSIVE;

            var result = new ListParametersResult();
            foreach (var kv in _parameters)
            {
                if (!recursive)
                {
                    bool getAll = (prefixList.Count == 0) && SeparatorsLessThanDepth(kv.Key);
                    if (!getAll)
                    {
                        bool prefixMatches = prefixList.Any(prefix =>
                        {
                            if (kv.Key == prefix)
                            {
                                return true;
                            }

                            if (kv.Key.StartsWith(prefix + Separator))
                            {
                                if ((ulong)depth == ListParameters_Request.DEPTH_RECURSIVE)
                                {
                                    return true;
                                }

                                var substr = kv.Key.Substring(prefix.Length + 1);
                                return SeparatorsLessThanDepth(substr);
                            }

                            return false;
                        });

                        if (!prefixMatches)
                        {
                            continue;
                        }
                    }
                }

                result.Names.Add(kv.Key);
                var lastSeparator = kv.Key.LastIndexOf(Separator);
                if (lastSeparator != -1)
                {
                    var prefix = kv.Key.Substring(0, lastSeparator);
                    if (!result.Prefixes.Contains(prefix))
                    {
                        result.Prefixes.Add(prefix);
                    }
                }
            }

            return result;
        }

        private class PostSetParametersDisposable : IDisposable
        {
            private readonly Action<IReadOnlyList<ParameterRecord>> _callback;
            private readonly ParameterHandler _handler;

            public PostSetParametersDisposable(ParameterHandler handler, Action<IReadOnlyList<ParameterRecord>> callback)
            {
                _handler = handler;
                _callback = callback;
            }

            public void Dispose()
            {
                _handler.RemovePostSetParametersCallback(_callback);
            }
        }
    }
}
